"""Render and verify the Alpha 3 handbook with ReportLab and pypdf."""

import argparse
from html import escape
from pathlib import Path
import re

from pypdf import PdfReader
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    KeepTogether,
    PageBreak,
    Paragraph,
    Preformatted,
    SimpleDocTemplate,
)


def block_text(lines):
    return "\n".join(lines).replace("\u2212", "-")


def paragraph_text(text, inline_code=False):
    text = re.sub(r"\[([^]]+)\]\([^)]*\)", r"\1", text)
    text = text.replace("\u2212", "-").replace("\u2011", "-")
    text = escape(text)
    return re.sub(r"`([^`]+)`", r"<font name='GuideCode' size='9'>\1</font>", text) if inline_code else text


def register_fonts(fonts):
    for alias, file_name in (
        ("GuideBody", "arial.ttf"),
        ("GuideBold", "arialbd.ttf"),
        ("GuideCode", "consola.ttf"),
    ):
        pdfmetrics.registerFont(TTFont(alias, str(fonts / file_name)))


def render(source, path, fonts, edition="ALPHA 3", metadata_title="QuantumDynamixLib Alpha 3 SDK Programming Handbook"):
    register_fonts(fonts)
    ink = colors.HexColor("#14263b")
    text = colors.HexColor("#223348")
    secondary = colors.HexColor("#40536b")
    rules = colors.HexColor("#bcc9d5")
    title = ParagraphStyle("Title", fontName="GuideBold", fontSize=29, leading=36,
                           textColor=ink, spaceAfter=16, alignment=TA_LEFT)
    section = ParagraphStyle("Section", fontName="GuideBold", fontSize=21, leading=27,
                             textColor=ink, spaceBefore=12, spaceAfter=13, keepWithNext=True)
    subsection = ParagraphStyle("Subsection", fontName="GuideBold", fontSize=12, leading=16,
                                textColor=ink, spaceBefore=7, spaceAfter=6, keepWithNext=True)
    prose = ParagraphStyle("Body", fontName="GuideBody", fontSize=10.5, leading=15.3,
                           textColor=text, spaceAfter=10, allowWidows=0, allowOrphans=0)
    code = ParagraphStyle("Code", fontName="GuideCode", fontSize=8.3, leading=11.2,
                          textColor=text, leftIndent=11, rightIndent=11, borderWidth=0.45,
                          borderColor=rules, borderPadding=8, backColor=colors.HexColor("#f3f6f9"),
                          spaceBefore=4, spaceAfter=14)
    document = SimpleDocTemplate(str(path), pagesize=letter, leftMargin=55, rightMargin=55,
                                 topMargin=61, bottomMargin=51,
                                 title=metadata_title,
                                 author="QuantumDynamixLib")
    sections = []
    buffer = []
    indented = []
    source_lines = source.splitlines()
    in_code = False
    started_section = False
    style_formulas = edition != "ALPHA 3"

    def flush_prose():
        if buffer:
            sections.append(Paragraph(paragraph_text(" ".join(buffer), style_formulas), prose))
            buffer.clear()

    def flush_code(lines):
        if lines:
            for line in lines:
                if pdfmetrics.stringWidth(line, code.fontName, code.fontSize) > document.width - 35:
                    raise ValueError(f"Code line exceeds the printable width: {line}")
            block = Preformatted(block_text(lines), code)
            sections.append(KeepTogether([block]) if style_formulas and len(lines) <= 30 else block)
            lines.clear()

    for line in source_lines:
        if line.startswith("~~~"):
            if in_code:
                flush_code(indented)
            else:
                flush_prose()
                flush_code(indented)
            in_code = not in_code
        elif in_code:
            indented.append(line)
        elif line.startswith("    "):
            flush_prose()
            indented.append(line[4:])
        elif not line:
            flush_prose()
            flush_code(indented)
        elif line.startswith("# "):
            flush_prose()
            sections.append(Paragraph(paragraph_text(line[2:]), title))
        elif line.startswith("## "):
            flush_prose()
            if started_section:
                sections.append(PageBreak())
            sections.append(Paragraph(paragraph_text(line[3:]), section))
            started_section = True
        elif line.startswith("### "):
            flush_prose()
            sections.append(Paragraph(paragraph_text(line[4:]), subsection))
        else:
            buffer.append(line)
    flush_prose()
    flush_code(indented)
    if in_code:
        raise ValueError("Unclosed code block")

    def furniture(canvas, doc):
        canvas.setFillColor(secondary)
        canvas.setFont("GuideBody", 8)
        canvas.drawString(55, 760, "QUANTUMDYNAMIXLIB SDK")
        canvas.drawRightString(557, 760, edition)
        canvas.setStrokeColor(rules)
        canvas.line(55, 750, 557, 750)
        canvas.line(55, 40, 557, 40)
        canvas.drawString(55, 28, ".NET 10  /  Engineering developer reference")
        canvas.drawRightString(557, 28, str(doc.page))

    document.build(sections, onFirstPage=furniture, onLaterPages=furniture)

    pdf = PdfReader(path)
    printed = "\n".join(page.extract_text() or "" for page in pdf.pages)
    compact = lambda value: re.sub(r"\s+", "", value)
    expected = re.findall(r"^~~~csharp\s*\n(.*?)^~~~", source, re.M | re.S)
    for index, block in enumerate(expected, 1):
        if compact(block) not in compact(printed):
            raise ValueError(f"Printed example {index} does not match the handbook source")
    print(f"{len(pdf.pages)} pages and {len(expected)} complete C# examples verified by text extraction.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--fonts", type=Path, default=Path("C:/Windows/Fonts"))
    parser.add_argument("--edition", default="ALPHA 3")
    parser.add_argument("--title", default="QuantumDynamixLib Alpha 3 SDK Programming Handbook")
    args = parser.parse_args()
    render(args.source.read_text(encoding="utf-8-sig"), args.destination, args.fonts, args.edition, args.title)


if __name__ == "__main__":
    main()
