"""검증된 720p 시연 영상으로 BUILD 4 ALL용 영문 자막 편집본을 만든다."""
from contextlib import closing
from pathlib import Path
import tempfile

from imageio_ffmpeg import count_frames_and_secs, read_frames, write_frames
from PIL import Image, ImageDraw, ImageFont, ImageOps


MEDIA = Path(__file__).resolve().parents[1] / "docs" / "media"
SIZE, FPS = (1280, 720), 24


def frames(name, start, seconds):
    with closing(read_frames(str(MEDIA / name), input_params=["-ss", str(start)])) as reader:
        meta = next(reader)
        if meta["size"] != SIZE or meta["fps"] != FPS:
            raise ValueError(f"{name} must be 1280x720 at 24 fps")
        for _ in range(round(seconds * FPS)):
            yield next(reader)


def card(heading, body, footer, image):
    page = Image.new("RGB", SIZE, "#132824")
    draw = ImageDraw.Draw(page)
    draw.rectangle((42, 65, 111, 70), fill="#6ee3bd")
    draw.multiline_text((40, 112), heading, font=ImageFont.load_default(size=52), fill="white", spacing=4)
    font = ImageFont.load_default(size=29)
    lines, words = [""], body.split()
    for word in words:
        candidate = (lines[-1] + " " + word).strip()
        if lines[-1] and draw.textlength(candidate, font=font) > 545:
            lines.append(word)
        else:
            lines[-1] = candidate
    draw.multiline_text((42, 325), "\n".join(lines), font=font, spacing=10, fill="#e0ede6")
    draw.multiline_text((42, 586), footer, font=ImageFont.load_default(size=22), spacing=7, fill="#a2e3ce")
    page.paste(ImageOps.fit(image, (602, 605)), (644, 56))
    return page.tobytes()


def main():
    with tempfile.TemporaryDirectory(dir=MEDIA) as folder:
        pending = Path(folder) / "demo.mp4"
        writer = write_frames(str(pending), SIZE, fps=FPS, codec="libx264", macro_block_size=1,
                              output_params=["-movflags", "+faststart"])
        next(writer)
        count = 0

        def hold(rgb, seconds):
            nonlocal count
            for _ in range(round(seconds * FPS)):
                writer.send(rgb)
                count += 1

        def clip(name, start, seconds):
            nonlocal count
            for rgb in frames(name, start, seconds):
                writer.send(rgb)
                count += 1

        try:
            with Image.open(MEDIA / "four-aisles.jpg") as image:
                hold(card("Warehouse robotics\nwithout a lab",
                          "How can students test a warehouse robot when they have no robot to borrow? Change a shipping order, then inspect what each camera actually read.",
                          "Python + MuJoCo   /   OpenCV + SQLite", image), 7)
            for stage, caption in (("before", "Choose March 5 and destination B."),
                                   ("after", "Order two long boxes, a tray and a loose roll.")):
                with Image.open(MEDIA / f"order-{stage}.jpg") as image:
                    page = Image.new("RGB", SIZE, "#132824")
                    shot = ImageOps.contain(image, (1220, 632))
                    page.paste(shot, ((SIZE[0] - shot.width) // 2, 6))
                    ImageDraw.Draw(page).text((46, 648), caption, fill="white",
                                              font=ImageFont.load_default(size=30))
                    hold(page.tobytes(), 4)
            clip("mixed-dispatch.mp4", 7, 12)
            clip("mixed-dispatch.mp4", 36, 8)
            with Image.open(MEDIA / "item-mismatch.png") as image:
                hold(card("Change one shelf", "In a separate run, the shelf address matches, but the item tag reads SUPPLIES instead of PARTS. Predict what each robot will do.",
                          "Controlled experiment   /   March 3", image), 7)
            clip("item-mismatch.mp4", 12, 11)
            with Image.open(MEDIA / "roll-cage.png") as image:
                hold(card("Back to the\nMarch 5 order",
                          "Each load needs the correct destination QR. Watch the Cart QR readings, the door latches and the final count at outbound.",
                          "Order B   /   Four items", image), 6)
            clip("mixed-dispatch.mp4", 55, 6)
            clip("mixed-dispatch.mp4", 67, 6)
            clip("mixed-dispatch.mp4", 78, 6)
            with Image.open(MEDIA / "item-mismatch.png") as image:
                hold(card("Check the prediction", "Students can compare the shelf and item scans, robot contacts and verified loads. SQLite preserves held stock and outstanding quantities for the next run.",
                          "Classroom exercise   /   Simulation measurements", image), 7)
        finally:
            writer.close()
        if count_frames_and_secs(str(pending))[0] != count or count > 180 * FPS:
            raise ValueError("check encoded frame count and duration")
        output = MEDIA / "build4all-demo.mp4"
        pending.replace(output)
        print(f"{count} frames, {count / FPS:.2f} s: {output}")


if __name__ == "__main__":
    main()
