# Configuration of the web page, which is made with Sphinx: see build_site.sh
import datetime
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "_ext"))
from cpp_lexer import StageCppLexer
from repository_links import GITHUB, ROOT, adapt_links, make_tabs

project = "mujoco_stage"
author = "Juan Jose Quiroz Omana"
copyright = f"2025-{datetime.date.today().year} {author}"
# The version of the project() of CMakeLists.txt
release = re.search(r"^ *VERSION ([0-9.]+)$", (ROOT / "CMakeLists.txt").read_text(), re.M).group(1)
version = release

extensions = ["myst_parser", "sphinx_design", "sphinx_copybutton"]
# alert: the notes of GitHub, > [!NOTE]
myst_enable_extensions = ["alert", "colon_fence"]
# The links to the headings, such as gui.md#editor, work as on GitHub
myst_heading_anchors = 4

exclude_patterns = ["_ext", "doxygen", "extra", "requirements.txt"]
language = "en"

html_theme = "pydata_sphinx_theme"
html_title = "mujoco_stage"
html_logo = "images/logo_small.png"
html_favicon = "images/logo_small.png"
html_static_path = ["_static"]
templates_path = ["_templates"]
html_extra_path = ["extra"]  # copied to the root of the site: 404.html
html_css_files = ["custom.css"]
html_show_sourcelink = False
html_context = {"default_mode": "auto"}  # light or dark, as in the system
html_theme_options = {
    "logo": {"text": "mujoco_stage"},
    # The pages are all in the same folder, so this relative link works in all of them
    "external_links": [{"name": "API reference", "url": "api/index.html"}],
    "icon_links": [{"name": "GitHub", "url": GITHUB, "icon": "fa-brands fa-github"}],
    "navbar_align": "left",
    "footer_center": ["capybaras"],
    "show_toc_level": 2,
}


def _source_read(app, docname, source):
    if Path(app.env.doc2path(docname)).suffix == ".md":
        source[0] = make_tabs(adapt_links(source[0], ROOT / "docs"))


def setup(app):
    app.add_config_value("cpp_lexer", (ROOT / "docs/_ext/cpp_lexer.py").read_text(), "env")  # with other colors, all the pages are written again
    app.connect("source-read", _source_read)
    for language in ("cpp", "c++"):
        app.add_lexer(language, StageCppLexer)
