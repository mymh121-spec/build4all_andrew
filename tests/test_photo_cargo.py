import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from xml.etree import ElementTree

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from build_scene import build
from rack_inspection import RackInspection


# 실제 브라우저 파일 입력과 저장 버튼이 만든 Blob을 통해 XML을 꺼낸다.
CHECK = """
<script>
(async()=>{
  const out=document.createElement("output"); out.id="test-result"; document.body.append(out);
  const assert=(condition,reason)=>{if(!condition) throw Error(reason)};
  const field=(id,value)=>{$(id).value=value;$(id).dispatchEvent(new Event("input"));};
  const jpeg=async photo=>new Promise(resolve=>photo.toBlob(resolve,"image/jpeg",.86));
  const upload=async(id,blob)=>{
    const transfer=new DataTransfer(); transfer.items.add(new File([blob],id+".jpg",{type:"image/jpeg"}));
    const ready=new Promise(resolve=>$(id).addEventListener("shotready",resolve,{once:true}));
    $(id).files=transfer.files;$(id).dispatchEvent(new Event("change"));
    await ready;
    assert(!shots[id].pending,"사진 처리가 끝나기 전에 완료 신호가 발생했습니다.");
  };
  try {
    await example();
    assert(current && !document.querySelector("#save").disabled,"example export disabled");
    assert(Math.abs(current.w-.14)<.002 && Math.abs(current.d-.20)<.002,"incorrect dimensions");
    const front=await jpeg(shots.front.photo),side=await jpeg(shots.side.photo);
    await upload("front",front);
    assert(!exampleMode && !shots.side.shape && !$("height").value && $("mass").value==="1","stale sample data");
    field("height","26");assert(!current && $("message").textContent.includes("옆면"),"missing side prompt");
    field("depthMode","assume");assert(current.d===current.w,"assumed depth");
    field("depthMode","manual");assert(!current,"missing depth accepted");
    field("depth","17");assert(current.d===.17,"manual depth ignored");
    field("shape","sphere");assert(current.w===.26 && current.d===.26,"sphere size");
    field("shape","cylinder");assert(current.w===current.d && !$("save").disabled,"cylinder size");
    field("shape","box"); assert(cargoXml(current).includes('type="box"'),"box export");
    field("shape","profile");field("depthMode","side");field("mass","0.5");
    await upload("side",side);
    assert(current && current.kind==="profile","two JPEGs");
    let download;
    HTMLAnchorElement.prototype.click=function(){
      assert(this.download==="photo-cargo.xml","filename");
      download=fetch(this.href).then(r=>r.text());
    };
    $("save").click();const xml=await download;
    const canvas=document.createElement("canvas");canvas.width=160;canvas.height=120;
    const ctx=canvas.getContext("2d");
    const uniform=()=>{ctx.fillStyle="white";ctx.fillRect(0,0,160,120);ctx.fillStyle="black";};
    const rejected=hint=>{
      try { analyse(ctx.getImageData(0,0,160,120)); } catch(e) { assert(e.message.includes(hint),e.message);return; }
      throw Error("invalid outline accepted");
    };
    uniform();rejected("윤곽");ctx.fillRect(0,30,42,40);rejected("가장자리");
    uniform();ctx.fillRect(20,30,35,40);ctx.fillRect(90,32,32,40);rejected("여러 개");
    uniform();await upload("front",await jpeg(canvas));
    assert(!current && $("save").disabled && shots.front.error,"stale export after bad photo");
    assert(document.documentElement.scrollWidth<=innerWidth,"horizontal overflow");
    canvas.width=320;canvas.height=240;
    ctx.fillStyle="white";ctx.fillRect(0,0,320,240);ctx.fillStyle="navy";ctx.fillRect(54,70,200,100);
    await readShot("front",canvas.toDataURL());field("shape","box");field("depthMode","manual");
    field("depth","17");field("height","6");field("mass",".21");
    field("skuCode","TEA_BOX");field("skuMarker","7");field("skuLoad",".24");
    HTMLAnchorElement.prototype.click=function(){
      assert(this.download==="TEA_BOX.json","SKU filename");
      download=fetch(this.href).then(r=>r.json());
    };
    download=null;$("skuSave").click();assert(download,$("skuMsg").textContent);
    out.textContent=JSON.stringify({xml,spec:await download});out.dataset.ok="yes";
  } catch(e) { out.textContent=String(e);out.dataset.ok="no"; }
})();
</script>
"""


class PhotoCargoTest(unittest.TestCase):
    def test_camera_inputs_to_warehouse(self):
        edge = Path(os.environ.get("ProgramFiles(x86)", "")) / "Microsoft/Edge/Application/msedge.exe"
        browser = (os.environ.get("CHROME_BIN") or shutil.which("chromium") or
                   shutil.which("google-chrome") or (str(edge) if edge.is_file() else None))
        if not browser:
            self.skipTest("requires a Chromium browser or CHROME_BIN")
        from html import unescape
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            shutil.copy(ROOT / "docs/sku.js", folder)
            page = folder / "photo-test.html"
            template = (ROOT / "docs/photo-cargo.html").read_text(encoding="utf-8")
            page.write_text(template.replace("</body></html>", CHECK + "</body></html>"), encoding="utf-8")
            xml = None
            for width in (1240, 390):
                with self.subTest(width=width):
                    proc = subprocess.run([browser, "--headless=new", "--disable-gpu", "--no-first-run",
                                           "--disable-background-networking", "--no-default-browser-check",
                                           "--disable-extensions", "--window-size=" + str(width) + ",850",
                                           "--user-data-dir=" + str(folder / "browser"),
                                           "--virtual-time-budget=7000", "--dump-dom", page.as_uri()],
                                          capture_output=True, timeout=90, check=True)
                    result = re.search(r'<output id="test-result" data-ok="(yes|no)">(.*?)</output>',
                                       proc.stdout.decode("utf-8"), re.DOTALL)
                    self.assertIsNotNone(result, "browser did not finish the photo workflow")
                    self.assertEqual(result[1], "yes", result[2])
                    exported = json.loads(unescape(result[2]))
                    xml = exported["xml"]
                    expected = json.loads((ROOT / "examples/cargo/TEA_BOX.json").read_text(encoding="utf8"))
                    self.assertEqual(exported["spec"], expected)
            cargo = folder / "photo-cargo.xml"
            self.assertIsNotNone(xml, "no exported cargo to simulate")
            cargo.write_text(xml, encoding="utf-8")
            mesh = ElementTree.fromstring(xml).find("asset/mesh")
            self.assertIsNotNone(mesh.get("vertex"))
            self.assertIsNone(mesh.get("file"))
            model, _ = build(four_aisles=True, rack_height_m=2.5, cargo_model=cargo)
            data = mujoco.MjData(model)
            mujoco.mj_step(model, data, nstep=500)
            mujoco.mj_forward(model, data)
            row = RackInspection(model).sample(data)
            self.assertEqual(row["cargo_state"], "supported")
            self.assertAlmostEqual(row["cargo_top_m"], 2.76, delta=.001)
            self.assertAlmostEqual(row["cargo_support_n"], 4.905, delta=.02)
            self.assertAlmostEqual(row["cargo_mass_kg"], .5)
            self.assertAlmostEqual(row["cargo_load_kg"], .5, delta=.002)
