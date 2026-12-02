"""Build the v1.5 PDF from report/report.md without running the simulator."""

from pathlib import Path

import markdown2
from xhtml2pdf import pisa

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "report.md"
OUTPUT = ROOT / "AIR5058_final_report.pdf"
HTML_OUTPUT = ROOT / "report.html"


def link_callback(uri: str, _rel: str) -> str:
    return str((ROOT / uri).resolve())


def main() -> None:
    markdown = SOURCE.read_text(encoding="utf-8")
    body = markdown2.markdown(
        markdown,
        extras=["tables", "fenced-code-blocks"],
    )
    html = f"""<!doctype html>
<html><head><meta charset="utf-8"><style>
@page {{ size: A4; margin: 16mm 15mm 17mm 15mm; }}
p {{ margin: 3pt 0 6pt; }}
body {{ font-family: STSong-Light, sans-serif; font-size: 9.5pt; line-height: 1.32; color: #222; }}
h1 {{ -pdf-keep-with-next: true; font-size: 19pt; border-bottom: 2px solid #333; padding-bottom: 4px; }}
h2 {{ -pdf-keep-with-next: true; font-size: 14pt; margin-top: 12px; border-bottom: 1px solid #aaa; padding-bottom: 2px; }}
h3 {{ -pdf-keep-with-next: true; font-size: 11pt; margin-top: 8px; }}
table {{ border-collapse: collapse; width: 100%; margin: 7px 0; font-size: 8.5pt; }}
th, td {{ border: 1px solid #999; padding: 3px 5px; vertical-align: top; }}
th {{ background: #eee; }}
code {{ font-family: DejaVu Sans Mono, monospace; font-size: 8pt; }}
img {{ width: 470pt; }}
</style></head><body>{body}</body></html>"""
    HTML_OUTPUT.write_text(html, encoding="utf-8")
    with OUTPUT.open("wb") as handle:
        result = pisa.CreatePDF(html, dest=handle, path=str(ROOT), link_callback=link_callback)
    if result.err:
        raise SystemExit(f"PDF build failed with {result.err} errors")
    print(f"wrote {HTML_OUTPUT}")
    print(f"wrote {OUTPUT}")


if __name__ == "__main__":
    main()
