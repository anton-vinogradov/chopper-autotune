"""Self-contained reports for the printer's file manager."""
from html import escape
import os
from pathlib import Path
from uuid import uuid4


STYLE = """
body { margin:auto; max-width:1024px; background:#f2f5f8; color:#183448;
       font:16px/1.5 system-ui,sans-serif; padding:clamp(10px,3vw,32px); }
header,section { background:white; padding:clamp(14px,3vw,28px); border-radius:14px;
                 margin-bottom:16px; overflow-wrap:anywhere; }
header { border-top:5px solid #087d77; }
small { font-weight:650; color:#086862; }
h1,h2 { line-height:1.2; margin:0; }
h1 { margin-top:8px; font-size:clamp(24px,4vw,36px); }
h2 { font-size:21px; }
h2:first-letter,small { text-transform:uppercase; }
p { margin:8px 0 0; max-width:80ch; }
section p { font-size:15px; color:#466276; }
"""


def write_page(path, title, heading, lines, charts):
    """Keep the decision readable without JavaScript and embed Plotly once per file."""
    target = Path(path)
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        tmp = target.with_name('.%s.%s.tmp' % (target.name, uuid4().hex))
        handle = tmp.open('x', encoding='utf-8')
        try:
            with handle as out:
                out.write('<!doctype html><html lang="en"><head><meta charset="utf-8">'
                          '<meta name="viewport" content="width=device-width, initial-scale=1">'
                          f'<title>{escape(title)}</title><style>{STYLE}</style></head><body>'
                          f'<header><small>Chopper Autotune · {escape(title)}</small>'
                          f'<h1>{escape(heading)}</h1>')
                for line in lines:
                    out.write(f'<p>{escape(line)}</p>')
                out.write('</header><noscript>Enable JavaScript to see the charts.</noscript>')
                for i, (name, note, figure) in enumerate(charts):
                    out.write(f'<section><h2>{escape(name)}</h2><p>{escape(note)}</p>')
                    figure.update_layout(template='plotly_white', font_color='#183448',
                                         margin=dict(l=12, r=12, t=22, b=14),
                                         xaxis_automargin=True, yaxis_automargin=True)
                    out.write(figure.to_html(full_html=False, include_plotlyjs=i == 0,
                                             config=dict(responsive=True, displaylogo=False)))
                    out.write('</section>')
                out.write('</body></html>')
                out.flush()
                os.fsync(out.fileno())
            os.replace(tmp, target)
        finally:
            tmp.unlink(missing_ok=True)
    except OSError as error:
        error._chopper_disk_write = str(target)
        raise
