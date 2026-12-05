"""FINAL_REPORT.md -> FINAL_REPORT.html -> Final Report - TSYP RAS x AESS - Team Sanafer.pdf (Microsoft Edge, headless).

Run from this folder:  python build_pdf.py   (needs: pip install markdown)
"""
import os
import subprocess

import markdown

HERE = os.path.dirname(os.path.abspath(__file__))
EDGE = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"

CSS = """
/* IEEE-style layout, matching the Phase 1 report: Times, single column, numbered centred headings */
@page { size: A4; margin: 18mm 17mm 18mm 17mm;
        @bottom-center { content: counter(page); font: 9pt "Times New Roman", serif; } }
body { font-family: "Times New Roman", Times, serif; font-size: 10.5pt; line-height: 1.28; color: #000;
       text-align: justify; hyphens: auto; }
h1 { font-size: 22pt; font-weight: normal; text-align: center; line-height: 1.2; margin: 2mm 6mm 2mm; }
p.subtitle { text-align: center; font-size: 13pt; font-style: italic; margin: 0 0 3mm; }
p.authors { text-align: center; font-size: 10pt; line-height: 1.35; margin: 0 0 6mm; }
p.abstract { font-size: 9.5pt; line-height: 1.25; margin: 0 0 1.5mm; }
p.keywords { font-size: 9.5pt; margin: 0 0 5mm; }
h2 { font-size: 11pt; font-weight: bold; text-transform: uppercase; text-align: center;
     margin: 5.5mm 0 1.5mm; break-after: avoid; letter-spacing: 0.2px; }
h3 { font-size: 10.5pt; font-weight: normal; font-style: italic; margin: 3mm 0 0.8mm; break-after: avoid; }
h3::after { content: "."; }
p { margin: 0 0 1.6mm; orphans: 3; widows: 3; }
ul, ol { margin: 0.5mm 0 1.8mm; padding-left: 6mm; }
li { margin: 0 0 0.4mm; }
table { border-collapse: collapse; width: 100%; margin: 0.8mm 0 3.5mm; font-size: 8.6pt; line-height: 1.2;
        break-inside: avoid; text-align: left; }
th, td { border: 0.6pt solid #000; padding: 0.9mm 1.6mm; vertical-align: top; }
th { font-weight: bold; }
.tcap { text-align: center; font-size: 8pt; line-height: 1.25; margin: 3mm 0 0; break-after: avoid;
        text-transform: uppercase; letter-spacing: 0.3px; }
figure { margin: 3mm 0 3.5mm; break-inside: avoid; text-align: center; }
figure img { display: block; max-width: 100%; max-height: 70mm; margin: 0 auto 1.5mm; }
figcaption { font-size: 8pt; text-align: center; }
code { font-family: "Courier New", monospace; font-size: 9pt; }
pre { border: 0.6pt solid #000; padding: 2mm; font-size: 6.9pt; line-height: 1.25; white-space: pre;
      overflow: hidden; break-inside: avoid; text-align: left; }
pre code { font-size: inherit; }
hr { display: none; }
a { color: #000; text-decoration: none; }
ol.refs { font-size: 8.6pt; line-height: 1.25; padding-left: 7mm; text-align: left; }
ol.refs li { margin-bottom: 0.8mm; }
ol.refs li::marker { content: "[" counter(list-item) "]  "; }
/* a block of text (heading + its paragraphs and lists, up to the next figure, table or heading) is never
   split across two pages: if it does not fit, it starts on the next page */
.blk { break-inside: avoid; }
.blk > :last-child { margin-bottom: 1.6mm; }
.tblk { break-inside: avoid; }
/* figures that follow each other sit side by side */
.figrow { display: flex; gap: 5mm; align-items: flex-end; justify-content: center; break-inside: avoid; margin: 3mm 0 3.5mm; }
.figrow figure { flex: 1 1 0; margin: 0; }
.figrow figure img { max-height: 85mm; }
li { break-inside: avoid; }
"""

ROMAN = ["I", "II", "III", "IV", "V", "VI", "VII", "VIII", "IX", "X", "XI", "XII", "XIII", "XIV", "XV",
         "XVI", "XVII", "XVIII", "XIX", "XX", "XXI", "XXII", "XXIII", "XXIV", "XXV"]


def ieee(body):
    """Number figures (Fig. N., caption below) and tables (TABLE N, title above, from the heading)."""
    import re
    n = [0]

    def fig(m):
        n[0] += 1
        alt = m.group(2)
        return f'<figure><img src="{m.group(1)}" alt="{alt}"><figcaption>Fig. {n[0]}. {alt}.</figcaption></figure>'

    body = re.sub(r'<p><img alt="([^"]*)" src="([^"]*)" ?/?></p>', lambda m: fig(re.match(r"(.*)\|(.*)", m.group(2) + "|" + m.group(1))), body)
    out, heading, k = [], "", 0
    for part in re.split(r"(<h[23][^>]*>.*?</h[23]>|<table>)", body):
        h = re.match(r"<h[23][^>]*>(.*?)</h[23]>", part)
        if h:
            heading = re.sub(r"<[^>]+>", "", h.group(1))
            heading = re.sub(r"^[\d.]+\s*", "", heading)
        if part == "<table>":
            out.append(f'<p class="tcap">Table {ROMAN[k]}<br>{heading}</p>')
            k += 1
        out.append(part)
    return blocks("".join(out))


def blocks(body):
    """Group the text between headings, figures and tables into unbreakable .blk divs."""
    import re
    token = re.compile(r'(<h[23][^>]*>.*?</h[23]>|<figure>.*?</figure>|<p class="tcap">.*?</table>|<pre>.*?</pre>)', re.S)
    out, cur = [], []

    def flush():
        if "".join(cur).strip():
            out.append('<div class="blk">' + "".join(cur) + "</div>")
        cur.clear()

    for part in token.split(body):
        if not part:
            continue
        if re.match(r"<h[23]", part):
            flush()
            cur.append(part)            # the heading opens the next text block
        elif part.startswith("<figure>"):
            flush()
            out.append(part)
        elif part.startswith('<p class="tcap">') or part.startswith("<pre>"):
            text = re.sub(r"<[^>]+>", "", re.sub(r"<h[23][^>]*>.*?</h[23]>", "", "".join(cur), flags=re.S)).strip()
            if cur and len(text) < 400:  # keep a heading or a short lead-in with its table / code block
                out.append('<div class="tblk">' + "".join(cur) + part + "</div>")
                cur.clear()
            else:
                flush()
                out.append('<div class="tblk">' + part + "</div>")
        else:
            cur.append(part)
    flush()
    html = "".join(out)
    # two or more figures in a row -> one side-by-side row
    return re.sub(r"(?:<figure>(?:(?!</figure>).)*</figure>\s*){2,}", lambda m: '<div class="figrow">' + m.group(0) + "</div>", html, flags=re.S)


def main():
    md = open(os.path.join(HERE, "FINAL_REPORT.md"), encoding="utf-8").read()
    body = ieee(markdown.markdown(md, extensions=["tables", "fenced_code", "toc"]))
    html = ("<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><title>Living Map: Final Technical Report (Team Sanafer)</title>"
            f"<style>{CSS}</style></head><body>{body}</body></html>")
    src = os.path.join(HERE, "FINAL_REPORT.html")
    open(src, "w", encoding="utf-8").write(html)
    pdf = os.path.join(HERE, "Final Report - TSYP RAS x AESS - Team Sanafer.pdf")
    url = "file:///" + src.replace("\\", "/").replace(" ", "%20")
    subprocess.run([EDGE, "--headless", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={pdf}", url],
                   check=True, capture_output=True)
    os.remove(src)
    print("wrote", pdf)


if __name__ == "__main__":
    main()
