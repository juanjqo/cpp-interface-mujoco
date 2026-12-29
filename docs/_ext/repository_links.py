"""Adapts the Markdown files, which are written for GitHub, to the web page: their links and their tabs."""
import re
from pathlib import Path

import myst_parser.sphinx_

ROOT = Path(__file__).resolve().parents[2]
GITHUB = "https://github.com/juanjqo/mujoco_stage"


def adapt_links(text, folder):
    """The files of the repository that are not pages of the site are linked on GitHub.

    folder is that of the Markdown file.
    """

    def replace(match):
        target, anchor = match.group(1), match.group(2) or ""
        path = (folder / target).resolve()
        if not path.exists():
            raise FileNotFoundError(f"The link {target} is broken")
        if path.parent == ROOT / "docs" and path.suffix == ".md":
            return f"]({path.name}{anchor})"
        return f"]({GITHUB}/blob/main/{path.relative_to(ROOT).as_posix()}{anchor})"

    return re.sub(r"\]\(((?:\.\./|docs/|examples/)[^)#\s]*)(#[^)\s]*)?\)", replace, text)


def make_tabs(text):
    """The sections between <!-- tabs --> and <!-- /tabs --> are tabs in the web page. On GitHub they are normal sections.

    To choose a tab, e.g., macOS, chooses it everywhere in the page.
    """

    def replace(match):
        sections = re.split(r"^### (.+)$", match.group(1), flags=re.M)[1:]
        tabs = "".join(
            f":::{{tab-item}} {name}\n:sync: {name.lower()}\n\n{body.strip()}\n:::\n\n"
            for name, body in zip(sections[::2], sections[1::2])
        )
        return f"::::{{tab-set}}\n:sync-group: system\n\n{tabs}::::"

    return re.sub(r"^<!-- tabs -->$(.*?)^<!-- /tabs -->$", replace, text, flags=re.M | re.S)


class Parser(myst_parser.sphinx_.Parser):
    """For the parts of README.md in other pages: `.. include:: ../README.md` with `:parser: repository_links`"""

    def parse(self, inputstring, document):
        super().parse(adapt_links(inputstring, ROOT), document)
