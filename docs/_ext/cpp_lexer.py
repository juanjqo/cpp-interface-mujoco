"""The colors of the C++ code: Pygments gives the same one to the types, the functions, the namespaces and the constants."""
import re

from pygments.filter import Filter
from pygments.lexers import CppLexer
from pygments.token import Comment, Keyword, Name, Operator, Punctuation, Text

CONSTANT = re.compile(r"[A-Z][A-Z0-9]*(_[A-Z0-9]+)*$|[ijkE]_$")  # also the units of the dual quaternions
CLASS = re.compile(r"[A-Z]\w*$")
NAMESPACES = {"DQ_robotics", "Eigen"}
CLASSES = {"DQ"}


class NameFilter(Filter):
    """Tells what each name is, from how it is written and from what is next to it."""

    def filter(self, lexer, stream):
        tokens = []
        for token, value in stream:
            if value == ":" and tokens and tokens[-1] == (Operator, ":"):
                tokens[-1] = (Punctuation, "::")
            else:
                tokens.append((token, value))
        code = [i for i, (token, value) in enumerate(tokens) if value.strip() and token not in Comment and token not in Text]
        for n, i in enumerate(code):
            token, name = tokens[i]
            if token in Name.Builtin:  # true, false, nullptr
                tokens[i] = (Keyword.Constant, name)
            if token not in (Name, Name.Function, Name.Class):
                continue
            following = [tokens[k][1] for k in code[n + 1:n + 3]] + ["", ""]
            previous = tokens[code[n - 1]] if n else (Text, "")
            if name in NAMESPACES or (following[0] == "::" and not CLASS.match(name)):
                token = Name.Namespace
            elif name in CLASSES or following[0] == "::":
                token = Name.Class
            elif CONSTANT.match(name):
                token = Name.Constant
            elif CLASS.match(name):
                token = Name.Class
            elif following[0] == "(" and not (previous[0] in Name.Class and following[1] != ")"):  # Simulator sim(...): a variable
                token = Name.Function
            else:
                token = Name
            tokens[i] = (token, name)
        yield from tokens


class StageCppLexer(CppLexer):
    """C++ as the pages show it."""

    def __init__(self, **options):
        super().__init__(**options)
        self.add_filter(NameFilter())
