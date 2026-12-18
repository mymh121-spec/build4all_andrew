"""출고 실습과 주문 내보내기를 브라우저에서 확인한다."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

DOCS = Path(__file__).resolve().parents[1] / "docs"
HELPERS = """
const byId=id=>document.getElementById(id);
const check=(condition,message)=>{if(!condition) throw new Error(message)};
const change=(id,value,event='change')=>{
    byId(id).value=value; byId(id).dispatchEvent(new Event(event,{bubbles:true}));
};
"""
LESSON = """
check(document.documentElement.lang==="ko" && !byId("language"),"기존 영문 링크도 한국어로 연결");
check(byId("reveal").disabled && byId("result").hidden,"prediction must come first");
change("guess","stop"); byId("reveal").click();
check(byId("feedback").textContent.includes("두 로봇의 기록"),"incorrect prediction feedback");
check(byId("changed").querySelector("tr.held").textContent.includes("판독 불가"),"held slot");
check(byId("changed").querySelector("tr.loaded").textContent.includes("SUPPLIES"),"peer shipment");
check(+byId("cursor").max>1 && byId("capture").src.startsWith("data:image/webp"),"원본 카메라 기록");
change("cursor",byId("cursor").max,"input");
check(byId("caption").textContent.includes("적재 확인"),"적재 시각");
change("guess","peer"); byId("reveal").click();
check(byId("feedback").textContent.startsWith("맞았습니다."),"correct prediction");
change("action","correct");byId("tryAction").click();
check(byId("recovered").hidden && byId("actionReply").textContent.includes("복구"),"ledger alone");
byId("restore").click();byId("tryAction").click();
check(!byId("recovered").hidden && byId("recovered").textContent.includes("PARTS #1"),"repair and resume");
check(byId("actionReply").textContent.includes("라벨"),"Korean repair");

change("mode","swapped"); check(byId("result").hidden,"stale result");
change("guess","peer"); byId("reveal").click();
check(byId("changed").querySelector("tr.held").textContent.includes("ROLL_TRAY"),"mismatch");
change("action","restart"); byId("tryAction").click();
check(byId("recovered").hidden && byId("actionReply").textContent.includes("이미"),"new order feedback");
change("action","dispatch"); byId("tryAction").click();
check(byId("actionReply").textContent.includes("부품 상자 한 개"),"short order feedback");
change("action","correct"); byId("tryAction").click();
check(!byId("recovered").hidden && byId("recovered").textContent.includes("SUPPLIES #3"),"existing receipt");
check(byId("recovered").textContent.includes("보관장 → P-01 → 출고장"),"resumed cart route");

check(document.documentElement.lang==="ko" && byId("feedback").textContent.includes("맞았습니다"),"한국어 정답 안내");
check(byId("recovered").textContent.includes("부족") || byId("recovered").textContent.includes("미피킹 없음"),"Korean recovery");
byId("showCompare").click();
const results=byId("policyResults").querySelectorAll("tbody tr");
check(results.length===3 && [...results].every(row=>row.cells[6].textContent==="2" && row.cells[7].textContent==="0"),"policy comparison");
"""

ORDERS = """
check(byId("days").childElementCount===0 && byId("save").disabled,"unexpected initial orders");
let download;
HTMLAnchorElement.prototype.click=function(){download=fetch(this.href).then(r=>r.json())};
async function exported(){byId("save").click();return (await download).orders}
change("day","2027-03-12");change("route","B");change("parts","1","input");
const first=await exported();
check(first.length===1 && first[0].destination==="B" && first[0].ship_date==="2027-03-12" && first[0].items.PARTS===1,"custom order polluted");
change("day","2027-03-03");change("route","A");change("supplies","3","input");
check((await exported()).length===2,"second date lost");
byId("loadExamples").click();byId("loadExamples").click();
const merged=await exported();
check(merged.length===3 && merged[0].items.SUPPLIES===3 && !merged[0].items.PARTS,"example overwrote user data");
change("mode","single"); check(byId("days").childElementCount===0,"fleet leaked into single");
byId("loadExamples").click();const single=await exported();
check(single.length===2 && single.every(row=>!("destination" in row)),"single mode export");
change("mode","fleet");check((await exported()).length===3,"fleet order lost");
"""

KG_ORDERS = """
let download;
HTMLAnchorElement.prototype.click=function(){download=fetch(this.href).then(r=>r.json())};
const exportSheet=()=>{byId("save").click();return download};
const limitKg=value=>change("maxLoad",value,"input");
const loads=()=>Array.from(byId("plan").querySelectorAll("strong"), el=>el.textContent);
change("day","2027-03-03");change("parts","1","input");change("supplies","2","input");
check(!("max_load_kg" in await exportSheet()) && loads().length===1,"blank cap must be optional");
limitKg("0.4");
check(loads().length===2 && loads()[0].includes("0.400 kg / 0.400 kg") &&
      loads()[1].includes("0.160 kg / 0.400 kg"),"wrong cart weights");
check(byId("status").textContent.includes("0.560 kg"),"total missing");
check((await exportSheet()).max_load_kg===.4,"missing kg in JSON");
for(const cap of ["0","-1","0.23"]){
    limitKg(cap);check(byId("save").disabled,"unsafe cart load allowed");
}
limitKg("0.4");change("mode","single");
check(byId("maxLoad").value==="","cap leaked between modes");
change("parts","2","input");limitKg("0.4");
check(byId("save").disabled && byId("status").textContent.includes("0.480 kg"),"pallet overweight");
limitKg("0.48");check(!byId("save").disabled,"exact pallet cap");
change("mode","fleet");check(byId("maxLoad").valueAsNumber===.4,"lost fleet cap");
change("day","2027-03-04");
addSku({sku:"TEST",handling:"box",marker:5,length_m:.15,width_m:.1,height_m:.06,mass_kg:.125,top_load_kg:.2});
change("qty_TEST","2","input");limitKg("0.25");
check(loads()[0].includes("0.250 kg / 0.250 kg"),"custom SKU mass");
limitKg("0.22");check(byId("save").disabled,"overweight SKU on earlier day");
"""


class BrowserDispatchTest(unittest.TestCase):
    def check_page(self, name, script):
        edge = Path(os.environ.get("ProgramFiles(x86)", "")) / "Microsoft/Edge/Application/msedge.exe"
        browser = (os.environ.get("CHROME_BIN") or shutil.which("chromium") or
                   shutil.which("google-chrome") or (str(edge) if edge.is_file() else None))
        if not browser:
            self.skipTest("requires Chromium or CHROME_BIN")
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            shutil.copy(DOCS / "sku.js", folder)
            page = folder / name
            source = (DOCS / name).read_text(encoding="utf8")
            probe = ("<script>(async()=>{const out=document.createElement('output');out.id='verdict';"
                     "document.body.append(out);try{" + HELPERS + script +
                     "out.textContent='PASS'}catch(err){out.textContent=String(err)}})()</script>")
            page.write_text(source.replace("</body>", probe + "</body>"), encoding="utf8")
            proc = subprocess.run([browser, "--headless=new", "--disable-gpu", "--no-first-run",
                                   "--disable-background-networking", "--no-default-browser-check",
                                   "--disable-extensions", "--user-data-dir=" + str(folder / "browser"),
                                   "--virtual-time-budget=7000", "--dump-dom", page.as_uri() + "?lang=en"],
                                  capture_output=True, timeout=90, check=True)
            verdict = re.search(r'<output id="verdict">([^<]*)</output>', proc.stdout.decode("utf8"))
            self.assertIsNotNone(verdict, "browser test script did not finish")
            self.assertEqual(verdict[1], "PASS")

    def test_prediction_recovery_and_comparison(self):
        self.check_page("dispatch-lab.html", LESSON)

    def test_explicit_order_examples(self):
        self.check_page("shipping-orders.html", ORDERS)

    def test_robot_file_export(self):
        self.check_page("robot-config.html", """
const initial=JSON.parse(byId("json").textContent);
check(initial.robots.R1.battery.capacity_ah===20 && initial.robots.R2.battery.nominal_voltage_v===48,"사양");
check(byId("R1estimate").textContent.includes("432.0 Wh"),"유효 에너지");
change("R1pack","PACK-48-02");check(byId("save").disabled,"중복 팩 번호");
change("R1pack","SPARE");change("R1low_pct","95");check(byId("save").disabled,"역전된 충전 기준");
change("R1low_pct","20");change("R2format","mjcf");change("R2file","../bad.xml");
check(byId("save").disabled,"상위 폴더 경로");
change("R2file","modules/housing.xml");check(!byId("save").disabled,"저장 활성화");
let download;
HTMLAnchorElement.prototype.click=function(){download=fetch(this.href).then(r=>r.json())};
byId("save").click();const result=await download;
check(result.robots.R2.upper_body.file==="modules/housing.xml" && result.robots.R1.battery.pack_id==="SPARE","파일 내용");
""")

    def test_cart_and_pallet_limits_in_kg(self):
        self.check_page("shipping-orders.html", KG_ORDERS)
