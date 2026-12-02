"""
Write figures/HSA_wrist_figures.docx: every figure from figures/manifest.csv with, under it, the script and function
that made it, the figure file, and the CSVs it was made from. Uploaded to Google Drive it converts to a Google Doc.

    python3 make_doc.py            # figures/ -> figures/HSA_wrist_figures.docx
    python3 make_doc.py paper      # paper/   -> paper/HSA_wrist_abstract_figures.docx
"""
import csv, datetime, pathlib, sys
from docx import Document
from docx.shared import Inches, Pt
ROOT = pathlib.Path(__file__).resolve().parent.parent; FIG = ROOT / (sys.argv[1] if len(sys.argv) > 1 else 'figures')  # figures | paper
PREFIX = 'HSA-UMI/data/figure_data/'
rows = list(csv.DictReader(open(FIG / 'manifest.csv')))
doc = Document()
for s in doc.sections: s.left_margin = s.right_margin = Inches(0.8)
doc.add_heading('HSA wrist figures' if FIG.name == 'figures' else 'HSA wrist: abstract figures and tables (matched sample sizes)', 0)
p = doc.add_paragraph(f'Generated {datetime.date.today()} from {PREFIX} (laptop path ~/hsa-ws/{PREFIX}). Every figure is made by one function in ')
p.add_run(PREFIX + 'scripts/make_figures.py').font.name = 'Courier New'; p.add_run('; the CSVs are built by '); p.add_run(PREFIX + 'scripts/build_figure_data.py').font.name = 'Courier New'
p.add_run(' and described in '); p.add_run(PREFIX + 'README.md').font.name = 'Courier New'; p.add_run('.')
def labelled(label, items):
    p = doc.add_paragraph(); r = p.add_run(label + ' '); r.bold = True
    for i, it in enumerate(items):
        if i: p.add_run(', ')
        r = p.add_run(it); r.font.name = 'Courier New'; r.font.size = Pt(9)
for r in rows:
    doc.add_heading(r['figure'], 1)
    doc.add_picture(str(ROOT / r['png']), width=Inches(6.6))
    doc.add_paragraph(r['caption']).runs[0].italic = True
    labelled('How it was made:', [f"{PREFIX}scripts/{'make_paper_figures.py' if FIG.name == 'paper' else 'make_figures.py'}  function {r['function']}()"])
    labelled('Figure file:', [PREFIX + r['png']])
    if r.get('sampling'): labelled('Sampling:', [r['sampling']])
    srcs = r['sources'].split(' | ')
    labelled(f'Data ({len(srcs)} file{"s" if len(srcs) > 1 else ""}):', [PREFIX + s for s in (srcs if len(srcs) <= 8 else srcs[:4] + ['...'] + srcs[-3:])])
    if len(srcs) > 8: doc.add_paragraph(f'(all {len(srcs)} files are listed in {PREFIX}figures/manifest.csv)').runs[0].font.size = Pt(8)
out = FIG / ('HSA_wrist_figures.docx' if FIG.name == 'figures' else 'HSA_wrist_abstract_figures.docx'); doc.save(out); print(out, out.stat().st_size // 1024, 'kB')
