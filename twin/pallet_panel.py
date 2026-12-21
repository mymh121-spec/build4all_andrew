"""Local operator console for PC-01. Poll committed SQLite events only."""

import sqlite3
import tkinter as tk
from contextlib import closing
from tkinter import ttk

from pallets import confirm, connect, history, rows
from outbound import Yard

INK = "#132b3b"
MUTED = "#486277"
TEAL = "#006d65"
PAPER = "#f2f6f8"
FONT = "Malgun Gothic"

STEPS = {
    "ready": "작업 생성", "insert": "포크 진입", "lift": "들어 올리기", "wait_zone": "진입 요청",
    "carry": "운반 시작", "lower": "내려놓기", "return": "안착 확인", "done": "지게차 복귀",
    "inspect": "검수", "unload": "수량 확인", "collect": "회수 확인",
}


def table(parent, columns, height):
    frame = ttk.Frame(parent)
    grid = ttk.Treeview(frame, columns=[h for h, _ in columns], show="headings",
                        height=height, selectmode="browse")
    for name, width in columns:
        grid.heading(name, text=name, anchor="w")
        grid.column(name, width=width, minwidth=55, anchor="w")
    bar = ttk.Scrollbar(frame, orient="vertical", command=grid.yview)
    grid.configure(yscrollcommand=bar.set)
    bar.pack(side="right", fill="y")
    grid.pack(fill="both", expand=True)
    frame.pack(fill="both", expand=True)
    return grid


class Panel:
    def __init__(self, root, db):
        self.root, self.db = root, db
        self.current = {}
        self.selected = None
        self.version = None
        self.action = None
        self.yard = Yard(db)
        root.title("PC-01  |  팔레트 · OUT · 트럭 관제")
        root.configure(bg=PAPER)
        root.minsize(930, 610)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure(".", font=(FONT, 10), background=PAPER, foreground=INK)
        style.configure("Treeview", rowheight=31, fieldbackground="white", background="white")
        style.configure("Treeview.Heading", font=(FONT, 10, "bold"), background="#dbe8ed",
                        padding=(5, 7), relief="flat")
        style.map("Treeview", background=[("selected", "#155c73")], foreground=[("selected", "white")])
        style.configure("Title.TLabel", font=(FONT, 12, "bold"))
        style.configure("Action.TButton", padding=8, background=TEAL, foreground="white")
        style.map("Action.TButton", background=[("disabled", "#c9d6db"), ("active", "#00544e")],
                  foreground=[("disabled", MUTED)])
        title = tk.Frame(root, bg=INK, padx=20, pady=12)
        title.pack(fill="x")
        tk.Label(title, text="PC-01    입고 팔레트", font=(FONT, 16, "bold"), bg=INK, fg="white").pack(side="left")
        self.summary = tk.Label(title, bg=INK, fg="#a3e6dd", font=(FONT, 10))
        self.summary.pack(side="right")
        pages = ttk.Notebook(root)
        pages.pack(fill="both", expand=True)
        main = ttk.Frame(pages, padding=(20, 10, 20, 12))
        pages.add(main, text="  입고 팔레트  ")
        dock = ttk.Frame(pages, padding=(20, 12))
        pages.add(dock, text="  OUT 대기장 · 트럭  ")
        self.dock_status = ttk.Label(dock, style="Title.TLabel")
        self.dock_status.pack(anchor="w", pady=(0, 10))
        self.out = table(dock, [("출고 칸", 104), ("운반구", 115), ("종류", 100), ("상태", 124),
                                ("수량", 75), ("화물 kg", 100), ("총 kg", 100), ("반납 회차", 95)], 5)
        self.out.tag_configure("ready", foreground=TEAL, background="#e5f4ee")
        self.out.tag_configure("busy", foreground="#85510d", background="#fff2dc")
        self.departure = ttk.Label(dock, style="Title.TLabel")
        self.departure.pack(anchor="w", pady=(16, 7))
        self.shipping = table(dock, [("회차", 74), ("트럭", 130), ("목적지", 85), ("운반구", 120),
                                     ("수량", 85), ("총 kg", 100), ("출발 시각 (UTC)", 195)], 6)
        filters = ttk.Frame(main)
        filters.pack(fill="x", pady=(0, 9))
        ttk.Label(filters, text="팔레트 현황", style="Title.TLabel").pack(side="left")
        self.all_runs = tk.BooleanVar(root)
        ttk.Checkbutton(filters, text="이전 운행 포함", variable=self.all_runs,
                        command=self.refresh).pack(side="right")
        self.listing = table(main, [("운행", 66), ("팔레트", 100), ("장비", 64), ("목표 칸", 80),
                                    ("상태", 172), ("입고 kg", 88), ("잔여 / 예정", 107), ("운행 결과", 155)], 5)
        self.listing.tag_configure("alert", foreground="#a02e21", background="#fff0ea")
        self.listing.tag_configure("closed", foreground=MUTED)
        self.listing.bind("<<TreeviewSelect>>", self.select)
        self.heading = ttk.Label(main, text="다른 터미널에서 python.exe twin/control_pc.py --viewer 를 실행하세요.",
                                 style="Title.TLabel")
        self.heading.pack(anchor="w", pady=(12, 6))
        self.log = table(main, [("기록 시각 (UTC)", 175), ("모의 초", 80), ("동작", 142), ("상태", 152),
                                ("잔여", 65), ("상세", 210)], 5)
        form = ttk.Frame(main)
        form.pack(fill="x", pady=(12, 2))
        ttk.Label(form, text="확인한 ID").pack(side="left")
        self.label = ttk.Entry(form, width=15)
        self.label.pack(side="left", padx=(8, 20))
        self.caption = ttk.Label(form, text="검수 수량")
        self.caption.pack(side="left")
        self.count = ttk.Entry(form, width=10)
        self.count.pack(side="left", padx=8)
        self.submit = ttk.Button(form, text="대기", style="Action.TButton", command=self.apply, state="disabled")
        self.submit.pack(side="right")
        self.note = ttk.Label(main, text="최신 운행을 1초마다 확인합니다.", foreground=MUTED)
        self.note.pack(anchor="w", pady=(5, 0))
        self.tick()

    def tick(self):
        try:
            version = self.db.execute("PRAGMA data_version").fetchone()[0]
            if version != self.version:
                self.refresh()
                self.version = version
        except sqlite3.Error as exc:
            self.note.configure(text=str(exc), foreground="#a02e21")
        self.root.after(1000, self.tick)

    def refresh(self):
        self.refresh_dock()
        run = None if self.all_runs.get() else self.db.execute("SELECT MAX(run_id) FROM pallet_runs").fetchone()[0]
        data = rows(self.db, run)
        self.current = {r["pallet_id"]: r for r in data}
        remaining = sum(r["remaining"] for r in data)
        alerts = sum(r["status"] in ("hold", "review", "interrupted") for r in data)
        self.summary.configure(text=f"팔레트 {len(data)}개     잔여 {remaining}개     보류·중단 {alerts}개")
        self.listing.delete(*self.listing.get_children())
        for pid, r in self.current.items():
            tag = "alert" if r["status"] in ("hold", "review", "interrupted") else ""
            if r["status"] == "collected":
                tag = "closed"
            self.listing.insert("", "end", iid=pid, tags=(tag,), values=(
                r["run_id"], pid, r["truck"], r["bay"], r["status_ko"], f"{r['cargo_kg']:g}",
                f"{r['remaining']} / {r['units']}", r["result"] or "진행 중"))
        if data:
            pid = self.selected if self.selected in self.current else data[0]["pallet_id"]
            self.listing.selection_set(pid)
            self.listing.see(pid)
            self.select()

    def refresh_dock(self):
        state = self.yard.snapshot()
        dock = state["dock"]
        names = {"arrived": "입차", "unloaded": "하차 완료", "loading": "상차 중",
                 "reserved": "예약", "reserved_folded": "전개 대기", "staged": "상차 대기"}
        status = f"{dock[0]['truck']}  {names[dock[0]['state']]}" if dock else "비어 있음"
        self.dock_status.configure(text=(
            f"도크  {status}      빈 롤테이너  {state['empty']['cart']}대      "
            f"빈 팔레트  {state['empty']['pallet']}개      보류  {len(state['hold'])}건"))
        self.out.delete(*self.out.get_children())
        for label, rows_at_out in state["queues"].items():
            by_slot = {r["slot"]: r for r in rows_at_out}
            for slot in range(1, state["capacity_per_route"]+1):
                row = by_slot.get(slot)
                name = f"{label} / {slot}"
                if not row:
                    self.out.insert("", "end", values=(name, "—", "—", "사용 가능"))
                    continue
                kind = "롤테이너" if row["kind"] == "cart" else "팔레트"
                tag = "ready" if row["state"] == "staged" else "busy"
                self.out.insert("", "end", tags=(tag,), values=(
                    name, row["asset_id"], kind, names[row["state"]], row["units"],
                    f"{row['cargo_kg']:g}", f"{row['gross_kg']:g}", row["inbound"] or "창고"))
        self.departure.configure(text="최근 출발 명세")
        self.shipping.delete(*self.shipping.get_children())
        for e in self.db.execute("""SELECT e.asset, e.trip, t.truck, e.recorded_utc FROM yard_event e
            JOIN yard_trip t ON e.trip=t.id WHERE e.action='shipped' ORDER BY e.seq DESC LIMIT 50"""):
            row = self.yard.asset(e["asset"])
            self.shipping.insert("", "end", values=(e["trip"], e["truck"], row["route"],
                row["asset_id"], row["units"], f"{row['gross_kg']:g}", e["recorded_utc"]))

    def select(self, _event=None):
        selected = self.listing.selection()
        if not selected:
            return
        pid = selected[0]
        r = self.current[pid]
        if getattr(self, "revision", None) == (pid, r["seq"], r["result"]):
            return
        self.revision = (pid, r["seq"], r["result"])
        self.selected = pid
        self.heading.configure(text=f"{pid}    {r['status_ko']}    ·    {r['remaining']}개 남음")
        self.log.delete(*self.log.get_children())
        for e in history(self.db, pid):
            self.log.insert("", 0, values=(e["recorded_utc"], e["sim_s"] if e["sim_s"] is not None else "—",
                                           STEPS.get(e["action"], e["action"]), e["status_ko"], e["remaining"],
                                           e["detail"]))
        state = r["status"]
        self.action = None
        title, tip = "처리 대기", "안착 확인과 해당 지게차 복귀 후 검수할 수 있습니다."
        if r["action"] in ("done", "inspect", "unload", "collect") or r["result"] is not None:
            if state in ("inspection", "hold"):
                self.action, title, tip = "inspect", "검수 기록", "팔레트 ID와 직접 확인한 총수량을 입력하세요."
            elif state in ("unloading", "partial"):
                self.action, title, tip = "unload", "잔여 수량 기록", "하역 후 팔레트에 남은 개수를 입력하세요. 전량을 내렸으면 0입니다."
            elif state == "empty":
                self.action, title, tip = "collect", "회수 확인", "빈 팔레트를 회수한 뒤 ID를 다시 입력하세요."
            elif state == "collected":
                tip = "회수 처리가 끝났습니다."
            else:
                tip = "안착과 복귀를 확인하지 못했습니다. 운행 기록에서 중단 사유를 확인하세요."
        for field, enabled in ((self.label, self.action in ("inspect", "collect")),
                               (self.count, self.action in ("inspect", "unload"))):
            field.configure(state="normal")
            field.delete(0, "end")
            if not enabled:
                field.configure(state="disabled")
        self.caption.configure(text="잔여 수량" if self.action == "unload" else "검수 수량")
        self.submit.configure(text=title, state="normal" if self.action else "disabled")
        self.note.configure(text=tip, foreground=MUTED)

    def apply(self):
        if not self.action:
            return
        try:
            count = None
            if self.action != "collect":
                raw = self.count.get().strip()
                if not raw.isdecimal() or len(raw) > 19:
                    raise ValueError("수량을 0 이상의 정수로 입력하세요.")
                count = int(raw)
            confirm(self.db, self.selected, self.action, label=self.label.get().strip(), count=count)
            self.refresh()
        except (ValueError, sqlite3.Error) as exc:
            self.note.configure(text=str(exc), foreground="#a02e21")


def show(path):
    with closing(connect(path)) as db:
        root = tk.Tk()
        Panel(root, db)
        root.mainloop()
