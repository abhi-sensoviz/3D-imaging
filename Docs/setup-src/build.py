"""Builds the setup document from setup.html and puts it in Docs as 3D-Scanner-1-Camera-2-or-4-Lights.pdf.

Run: python3 build.py      (needs google-chrome and pdftotext; no extra Python packages)

Every {{name}} in setup.html is replaced by its value from numbers.json (made by make_figs.py) or shadows.json (made by
shadow_study.py). A name that is in neither file stops the build.

Chrome prints the page twice or more: the first pass finds the page of every heading, the next writes those page
numbers into the contents, until the numbers no longer change."""
import json, os, re, shutil, subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(HERE, "build")                      # the passes go here (not kept in git)
FINAL = os.path.normpath(os.path.join(HERE, "..", "3D-Scanner-1-Camera-2-or-4-Lights.pdf"))
BUILT = os.path.join(HERE, "setup_built.html")          # next to setup.html, so fig/ and shots/ are found

values = {}
for name in ("numbers.json", "shadows.json"):
    with open(os.path.join(HERE, name), encoding="utf-8") as f:
        values.update(json.load(f))


def fill(match):
    key = match.group(1)
    if key not in values:
        raise SystemExit(f"setup.html uses {{{{{key}}}}}, but numbers.json and shadows.json do not have it. "
                         "Run make_figs.py and shadow_study.py again?")
    return str(values[key])


with open(os.path.join(HERE, "setup.html"), encoding="utf-8") as f:
    src = re.sub(r"\{\{(\w+)\}\}", fill, f.read())
assert "{{" not in src, "a {{ was left over"
heads = re.findall(r'<h([12]) id="([^"]+)">(.*?)</h\1>', src, re.S)


def plain(h):
    return re.sub(r"\s+", " ", re.sub(r"<[^>]+>", " ", h)).replace("&amp;", "&").strip()


def toc(pages):
    rows = []
    for level, hid, inner in heads:
        num, _, title = plain(inner).partition(" ")
        rows.append(f'<a class="t{level}" href="#{hid}"><span class="tn">{num}</span><span class="tt">{title}</span>'
                    f'<span class="tp">{pages.get(hid, "")}</span></a>')
    return "\n".join(rows)


def render(pages, out):
    with open(BUILT, "w", encoding="utf-8") as f:
        f.write(src.replace("<!--TOC-->", toc(pages)))
    subprocess.run([os.path.join(HERE, "print.sh"), BUILT, out], check=True, capture_output=True)
    text = subprocess.run(["pdftotext", "-layout", out, "-"], capture_output=True, text=True, check=True).stdout
    return [re.sub(r"\s+", " ", p.replace("ﬁ", "fi").replace("ﬂ", "fl")) for p in text.split("\f")]


def locate(texts):
    contents = next(i for i, t in enumerate(texts) if "Contents" in t)
    found = {}
    for level, hid, inner in heads:
        t = plain(inner)
        page = next((i + 1 for i in range(contents + 1, len(texts)) if t in texts[i]), None)
        if page is None:
            print("NOT FOUND:", t)
        else:
            found[hid] = str(page)
    assert found.get(heads[0][1]) == str(contents + 2), "the contents are longer than one page"
    return found


os.makedirs(WORK, exist_ok=True)
pages = {hid: "00" for _, hid, _ in heads}
for n in range(1, 5):
    out = os.path.join(WORK, f"pass{n}.pdf")
    found = locate(render(pages, out))
    if n > 1 and found == pages:
        break
    pages = found
else:
    raise SystemExit("The page numbers keep changing; the document was not copied.")
os.remove(BUILT)
shutil.copyfile(out, FINAL)
print("pages:", " ".join(f"{h}:{p}" for h, p in pages.items()))
print("written", FINAL)
