"""Index a local paper and render selected PDF pages for visual checks."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pdf", type=Path)
    parser.add_argument("--find", action="append", default=[], help="repeat for more terms")
    parser.add_argument("--pages", type=int, nargs="+", help="PDF page numbers starting at 1")
    args = parser.parse_args()
    if not args.pdf.is_file():
        parser.error("Expected a local PDF file")
    if not shutil.which("pdftotext") or (args.pages and not shutil.which("pdftoppm")):
        parser.error("Install Poppler (poppler-utils on Ubuntu)")
    pdf = args.pdf.resolve()
    digest = hashlib.sha256(pdf.read_bytes()).hexdigest()
    result = subprocess.run(["pdftotext", "-layout", "-enc", "UTF-8", str(pdf), "-"],
                            stdout=subprocess.PIPE, check=True)
    pages = result.stdout.decode("utf-8").removesuffix("\f").split("\f")
    if any(not 1 <= n <= len(pages) for n in args.pages or []):
        parser.error(f"Expected PDF pages in 1..{len(pages)}")
    out = Path("runs/papers") / digest[:16]
    out.mkdir(parents=True, exist_ok=True)
    lines = [pdf.name, f"SHA256 {digest}", f"{len(pages)} pages"]
    for term in args.find:
        hits = [str(i) for i, page in enumerate(pages, 1) if term.casefold() in page.casefold()]
        lines.append(f"{term} -> {', '.join(hits) or 'no text match'}")
    if not any(page.strip() for page in pages):
        lines.append("No embedded text found. Inspect page images or use OCR.")
    for n, page in enumerate(pages, 1):
        (out / f"page-{n}.txt").write_text(page, encoding="utf-8")
    for n in args.pages or []:
        subprocess.run(["pdftoppm", "-f", str(n), "-l", str(n), "-singlefile",
                        "-r", "150", "-png", str(pdf), str(out / f"page-{n}")], check=True)
    report = "\n".join(lines)
    (out / "index.txt").write_text(report + "\n", encoding="utf-8")
    print(report, out, sep="\n")


if __name__ == "__main__":
    main()
