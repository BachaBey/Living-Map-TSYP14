"""FINAL_REPORT.md -> FINAL_REPORT.html -> Living_Map_Final_Report.pdf (Microsoft Edge, headless).

Run from this folder:  python build_pdf.py   (needs: pip install markdown)
"""
import os
import subprocess

import markdown

HERE = os.path.dirname(os.path.abspath(__file__))
EDGE = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"

CSS = """
@page { size: A4; margin: 16mm 15mm 16mm 15mm; }
body { font-family: "Segoe UI", Arial, sans-serif; font-size: 10pt; line-height: 1.45; color: #111; }
h1 { font-size: 22pt; margin: 0 0 4mm; border-bottom: 3px solid #d62828; padding-bottom: 2mm; }
h2 { font-size: 14pt; margin: 8mm 0 2mm; border-bottom: 1px solid #bbb; padding-bottom: 1mm;
     break-after: avoid; }
h3 { font-size: 11.5pt; margin: 5mm 0 1.5mm; break-after: avoid; }
p, li { orphans: 3; widows: 3; }
table { border-collapse: collapse; width: 100%; margin: 2mm 0 3mm; font-size: 9pt; break-inside: avoid; }
th, td { border: 1px solid #999; padding: 1.2mm 2mm; vertical-align: top; text-align: left; }
th { background: #f0f0f0; }
code { font-family: Consolas, monospace; font-size: 8.8pt; background: #f4f4f4; padding: 0 1px; }
pre { background: #f4f4f4; border: 1px solid #ddd; padding: 2.5mm; font-size: 6.9pt; line-height: 1.3;
      white-space: pre; overflow: hidden; break-inside: avoid; }
pre code { background: none; padding: 0; font-size: inherit; }
img { display: block; max-width: 100%; max-height: 105mm; margin: 3mm auto; break-inside: avoid; }
hr { border: 0; border-top: 1px solid #ccc; margin: 5mm 0; }
a { color: #1d5fa8; text-decoration: none; }
"""


def main():
    md = open(os.path.join(HERE, "FINAL_REPORT.md"), encoding="utf-8").read()
    body = markdown.markdown(md, extensions=["tables", "fenced_code", "toc"])
    html = ("<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><title>Living Map: Final Technical Report</title>"
            f"<style>{CSS}</style></head><body>{body}</body></html>")
    src = os.path.join(HERE, "FINAL_REPORT.html")
    open(src, "w", encoding="utf-8").write(html)
    pdf = os.path.join(HERE, "Living_Map_Final_Report.pdf")
    url = "file:///" + src.replace("\\", "/").replace(" ", "%20")
    subprocess.run([EDGE, "--headless", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={pdf}", url],
                   check=True, capture_output=True)
    os.remove(src)
    print("wrote", pdf)


if __name__ == "__main__":
    main()
