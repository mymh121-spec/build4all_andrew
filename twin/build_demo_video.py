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
            with Image.open(MEDIA / "warehouse-sphere.jpg") as image:
                hold(card("Warehouse robotics\nwithout a lab",
                          "What tells a robot to stop before it hits a fallen box? Students can run this warehouse on a laptop and inspect what the controller measured.",
                          "BUILD 4 ALL  /  Warehouse digital twin", image), 8)
            clip("four-aisles.mp4", 2, 10)
            clip("four-aisles.mp4", 42, 6)
            with closing(frames("obstacle-stop.mp4", 0, 1)) as first:
                image = Image.frombytes("RGB", SIZE, next(first)).crop((24, 82, 930, 630))
            hold(card("Change the starting\nposition of one box",
                      "The same patrol runs again. This time the center of mass starts beyond the edge of a 2.5 m shelf. Gravity takes over.",
                      "python twin/run_warehouse.py --four-aisles\n--rack-height-m 2.5 --cargo-layout fall\n--replay-html patrol.html", image), 8)
            clip("obstacle-stop.mp4", 0, 9.45)
            with Image.open(MEDIA / "patrol-replay.jpg") as image:
                replay = Image.new("RGB", SIZE, "#17232c")
                replay.paste(ImageOps.contain(image, (950, 685)), (0, 19))
                draw = ImageDraw.Draw(replay)
                draw.multiline_text((965, 126), "Replay the stop", font=ImageFont.load_default(size=31), fill="white")
                draw.multiline_text((965, 212), "Two rows of range rays\nscan ahead of the base.\n\nBraking began at 43 cm.\nThe final gap was 31 cm.\n\nScrub the offline report\nto compare the route,\nlift and cargo readings.",
                                    font=ImageFont.load_default(size=21), spacing=6, fill="#d4e8de")
                hold(replay.tobytes(), 9)
            clip("bread-tray-transfer.mp4", 15, 7)
            clip("bread-tray-transfer.mp4", 26, 9)
            clip("sphere-carry.mp4", 13, 12)
            with Image.open(MEDIA / "bread-tray.jpg") as image:
                hold(card("A classroom\nexperiment",
                          "Predict what changes when the box starts 5 cm over the edge. Run the same controller and compare support force, overhang and stopping distance in the log.",
                          "Python + MuJoCo   |   Offline HTML replay\nG1 upper body from Unitree / MuJoCo Menagerie", image.crop((576, 0, 1152, 342))), 9)
        finally:
            writer.close()
        if count_frames_and_secs(str(pending))[0] != count or count > 180 * FPS:
            raise ValueError("check encoded frame count and duration")
        output = MEDIA / "build4all-demo.mp4"
        pending.replace(output)
        print(f"{count} frames, {count / FPS:.2f} s: {output}")


if __name__ == "__main__":
    main()
