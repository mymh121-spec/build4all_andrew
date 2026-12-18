"""Read-only replay of the actual camera calls. Perturbations never steer the robot."""
import base64
import json
import cv2
import numpy as np


def variants(frame):
    yield "원본", frame
    yield "저조도", np.clip(frame.astype(float) * .17, 0, 255).astype(np.uint8)
    yield "흐림", cv2.GaussianBlur(frame, (13, 13), 4)
    covered = frame.copy()
    w = frame.shape[1]
    covered[:, 2*w//5:3*w//5] = 95
    yield "중앙 가림", covered


class Replay:
    def __init__(self):
        self.frames = []
        self.run_id = ""

    def __call__(self, time, robot, lens, frame, detector, code):
        samples = []
        for label, view in variants(frame):
            try:
                value = code if view is frame else detector.read(view)
            except cv2.error:
                # 가림 영상에서 QR 후보가 없을 때 일부 OpenCV 버전은 예외를 던진다.
                value = None
                label += " · 검출기 오류"
            ok, buf = cv2.imencode(".png", cv2.cvtColor(view, cv2.COLOR_RGB2BGR))
            if not ok:
                raise IOError("Cannot encode camera image")
            samples.append([label, value, base64.b64encode(buf).decode()])
        matches = sum(row[1] == code for row in samples[1:])
        self.frames.append(dict(run=self.run_id, t=round(time, 3), robot=robot, lens=lens,
                                matches=matches if code is not None else None, samples=samples))

    def write(self, path):
        if path.suffix.lower() != ".html":
            raise ValueError("카메라 기록 파일은 .html로 지정하세요.")
        data = json.dumps(self.frames, ensure_ascii=False).replace("<", r"\u003c")
        path.write_text(PAGE.replace("FRAMES", data), encoding="utf8")


PAGE = """<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>카메라 판독 기록</title><style>
body{margin:5%;background:#10272c;color:#e2f1ec;font:16px system-ui}
button,input{accent-color:#62e0c2;padding:10px}input{width:65%}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(250px,1fr));gap:16px}
figure{margin:0;background:#1e3940;padding:12px;border-radius:8px}img{width:100%}
</style><h1>카메라 판독 기록</h1>
<p>모의 시간 순서 · 변형 3종의 원본 일치 횟수는 판독 안정성 지표입니다. 정답 확률은 측정하지 않습니다.</p>
<button id="play">자동 재생</button> <input aria-label="판독 순서" type="range" min="0" value="0">
<h2></h2><main></main><script>
const frames=FRAMES,slider=document.querySelector("input"),play=document.querySelector("button");
let timer;
function show(){
 const f=frames[slider.value];
 document.querySelector("h2").textContent=[f.run,f.t+" s",f.robot+f.lens,
    f.matches===null?"원본 판독 불가":"변형 일치 "+f.matches+"/3"].join(" · ");
 document.querySelector("main").replaceChildren(...f.samples.map(([name,value,image])=>{
  const box=document.createElement("figure"),img=document.createElement("img");
  img.src="data:image/png;base64,"+image;img.alt=name;box.append(img,name+" · "+(value??"판독 불가"));return box
 }));
}
slider.max=frames.length-1; slider.oninput=show;
play.onclick=()=>{if(timer){clearInterval(timer);timer=null;play.textContent="자동 재생"}
 else{timer=setInterval(()=>{slider.value=(+slider.value+1)%frames.length;show()},1350);play.textContent="정지"}};
if(frames.length)show();
</script></html>"""
