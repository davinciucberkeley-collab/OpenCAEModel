"""Reply -> HTML for the console output (Qt-free): the text, a table, the assumptions that were made, the job link.
Chips and questions are widgets, not HTML (see the controller)."""
from __future__ import annotations

import html

from opencae.engine.core import Reply

COLORS = {"ok": "#9ece6a", "info": "#c0caf5", "warn": "#e0af68", "err": "#f7768e", "question": "#e0af68",
          "running": "#73daca", "dim": "#7f849c", "cmd": "#7aa2f7"}
MAX_ROWS = 60


def cell(v) -> str:
    if isinstance(v, float):
        return f"{v:.4g}"
    return "" if v is None else str(v)


def table_html(table) -> str:
    head = "".join(f"<th align='left' style='padding:1px 10px 1px 0; color:#7f849c;'>{html.escape(str(c))}</th>"
                   for c in table.columns)
    rows = []
    for r in table.rows[:MAX_ROWS]:
        rows.append("<tr>" + "".join(
            f"<td style='padding:1px 10px 1px 0;'>{html.escape(cell(v))}</td>" for v in r) + "</tr>")
    more = ""
    if len(table.rows) > MAX_ROWS:
        more = (f"<tr><td colspan='{len(table.columns)}' style='color:#7f849c;'>"
                f"… {len(table.rows) - MAX_ROWS} more rows</td></tr>")
    title = (f"<div style='color:#7f849c; margin-top:3px;'>{html.escape(table.title)}</div>" if table.title else "")
    return (f"{title}<table cellspacing='0' cellpadding='0' style='margin:2px 0 4px 8px;'>"
            f"<tr>{head}</tr>{''.join(rows)}{more}</table>")


def text_html(text: str, kind: str) -> str:
    color = COLORS.get(kind, COLORS["info"])
    body = "<br>".join(html.escape(line) or "&nbsp;" for line in str(text).split("\n"))
    return f"<div style='color:{color};'>{body}</div>"


def assumption_html(a) -> str:
    desc = a.describe() if hasattr(a, "describe") else str(a)
    aid = getattr(a, "id", "")
    return (f"<div style='color:#e0af68; margin-left:8px;'>assumed: {html.escape(desc)} "
            f"&mdash; <a href='chg:{aid}'>change</a> &middot; <a href='ok:{aid}'>confirm</a></div>")


def reply_html(rep: Reply, job_link: str = "", with_text: bool = True) -> str:
    out = []
    if with_text and rep.text:
        out.append(text_html(rep.text, rep.kind))
    if rep.table is not None:
        out.append(table_html(rep.table))
    for a in rep.assumptions:
        out.append(assumption_html(a))
    if job_link:
        out.append(f"<div style='margin-left:8px;'><a href='job:{html.escape(job_link)}'>"
                   f"Show in the Progress Monitor</a></div>")
    return "".join(out)
