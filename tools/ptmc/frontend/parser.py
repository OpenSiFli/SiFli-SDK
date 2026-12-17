# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Syntax of a PTM source file: tokens to :mod:`ptmc.frontend.syntax`, by recursive descent.

In the grammar below ``{ x }`` is any number of ``x``, ``[ x ]`` an optional ``x``,
a quoted text a token, ``NAME`` and ``NUMBER`` the tokens of
:mod:`ptmc.frontend.lexer`.  ``sep`` is ``;`` or a new line: a statement
has to be followed by one of ``;``, ``}`` or a new line.  A statement goes
on at the start of the next line when the grammar takes the token there as
its continuation: a binary operator continues the expression before it, and
``while``, ``hold``, ``else`` and the ``in`` of a variable continue the
statement they belong to.  A call ``(``, an index ``[``, a member ``.`` and
a decrement ``--`` belong to what they follow only on its line.

.. code-block:: ebnf

    file       = { item } ;
    item       = const | fn | proc | instance ;
    const      = "const" NAME "=" expr ;
    fn         = "fn" NAME params [ "->" type ] [ "!" effects ] block ;
    proc       = "proc" NAME params [ "psc" expr ] [ "in" ( "tcm" | "ram" ) ] block ;
    params     = "(" [ param { "," param } [ "," ] ] ")" ;
    param      = NAME ":" type ;
    type       = NAME [ "<" type_arg { "," type_arg } [ "," ] ">" ] ;
    type_arg   = [ NAME "=" ] bitor ;
    effects    = "{" [ effect_item { "," effect_item } [ "," ] ] "}" ;
    effect_item = "time" ":" expr [ ".." [ expr ] ]
               | "words" ":" expr
               | "regs" ":" "[" [ NAME { "," NAME } [ "," ] ] "]" ;
    instance   = "instance" NAME "=" NAME "(" [ binding { "," binding } [ "," ] ] ")"
                 [ "on" "core" expr ] ;
    binding    = NAME "=" ( "CH" "[" expr ".." expr "]" | CHn | EVTn ) ;

    block      = "{" { stmt sep } "}" ;
    stmt       = [ "pub" ] "let" NAME ":" NAME [ "in" NAME ] [ "=" expr ]
               | "loop" block [ "while" expr ]
               | "repeat" expr block
               | if
               | "break" | "continue"
               | wait
               | "let" NAME "=" ( "now" | wait | expr )
               | "static_assert" "(" "now" "-" NAME ( "==" | ">=" | "<=" ) expr ")"
               | "idle" expr
               | "tick" "{" { effect sep } "}" [ "hold" expr ]
               | "comptime" "for" NAME "in" expr ".." expr block
               | comptime_if
               | effect ;
    if         = "if" expr block [ "else" ( block | if ) ] ;
    comptime_if = "comptime" "if" expr block [ "else" ( block | comptime_if ) ] ;
    wait       = "wait" expr [ "hold" expr ] ;
    effect     = postfix ( "=" | "+=" | "-=" | "^=" | "&=" | "|=" | "<<=" | ">>=" | "*=" | "/=" | "%=" ) expr
               | postfix ;                               (* a call: rx.clear(), f(x) *)

    expr       = and { "||" and } ;
    and        = cmp { "&&" cmp } ;
    cmp        = bitor [ ( "==" | "!=" | "<" | ">" | "<=" | ">=" ) bitor ] ;
    bitor      = bitxor { "|" bitxor } ;
    bitxor     = bitand { "^" bitand } ;
    bitand     = shift { "&" shift } ;
    shift      = sum { ( "<<" | ">>" ) sum } ;
    sum        = product { ( "+" | "-" ) product } ;
    product    = unary { ( "*" | "/" | "%" ) unary } ;
    unary      = ( "-" | "!" | "~" ) unary | postfix ;
    postfix    = primary { "[" expr "]" | "." NAME | "(" [ expr { "," expr } [ "," ] ] ")" | "--" } ;
    primary    = NUMBER | "true" | "false" | "now" | NAME | "trigger" | "pad"
               | "mem" "[" expr "]"
               | "(" expr ")" | "(" expr "," [ expr { "," expr } [ "," ] ] ")" ;

Binary operators of one level associate to the left; a comparison does not
chain.  The arguments of a type stop at ``bitor``, so that the ``>`` that
closes them is no comparison.

What a well formed tree means, which names are what and which expressions
are effects or predicates, is for :mod:`ptmc.frontend.expand`.  The
constructs of later versions (``bind`` parameters, ``call``, ``asm``,
``system``, ``import``) are recognised here and refused with E0812.  The
words ``reg``, ``drop`` and ``using``, which the language no longer has, are
recognised too and refused with E0823, whose hint gives the form that
replaces them.

**Recovery.**  An error in a statement skips to the end of that statement:
the next ``;`` or new line outside brackets, or the ``}`` that closes the
block.  An error in the head of an item skips to the next item keyword at
the start of a line.  So an error is reported once and the statements after
it are still read; a second error at the position of one already reported
is not.
"""

from __future__ import annotations

import contextlib
import re
from typing import Callable
from typing import Iterator
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import TypeVar
from typing import Union

from ..diag import Diagnostic
from ..diag import Loc
from ..diag import Note
from ..machine import isa
from . import lexer
from . import syntax as s
from .lexer import Token

T = TypeVar("T")

_ITEMS = ("const", "fn", "proc", "instance", "system", "import")
_ASSIGN = ("=", "+=", "-=", "^=", "&=", "|=", "<<=", ">>=", "*=", "/=", "%=")
#: Binary operators by level, loosest first; :data:`_COMPARE` is the level that does not chain.
_LEVELS: Tuple[Tuple[str, ...], ...] = (
    ("||",), ("&&",), ("==", "!=", "<", ">", "<=", ">="), ("|",), ("^",), ("&",), ("<<", ">>"), ("+", "-"),
    ("*", "/", "%"),
)
_COMPARE = 2
_BITOR = 3
_MAX_DEPTH = 48
_NUMBERED = re.compile(r"^(CH|EVT)(\d+)$")
_LATER = {
    "bind": "a `bind` parameter takes its value when the program is loaded, which is v2",
    "call": "`call` of a TCM subroutine is v2",
    "asm": "an `asm` block is v2",
    "system": "a `system` of several cores is v3",
    "import": "`import` of another source file is a construct of a later version",
}
#: Words the language no longer has, refused with E0823.
_REMOVED = ("reg", "drop", "using")


class _Fail(Exception):
    """An error was recorded; the caller recovers."""


class _Parser:
    def __init__(self, toks: List[Token], file: str) -> None:
        self.toks = toks
        self.pos = 0
        self.filename = file
        self.found: List[Diagnostic] = []
        self._reported = set()
        self._depth = 0

    @contextlib.contextmanager
    def _nested(self, loc: Loc) -> Iterator[None]:
        self._depth += 1
        if self._depth > _MAX_DEPTH:
            self._depth -= 1
            raise self.fail("E0703", f"nesting exceeds the limit of {_MAX_DEPTH}", loc)
        try:
            yield
        finally:
            self._depth -= 1

    # ---- tokens ---------------------------------------------------------------

    def peek(self, ahead: int = 0) -> Token:
        return self.toks[min(self.pos + ahead, len(self.toks) - 1)]

    def next(self) -> Token:
        tok = self.peek()
        if tok.kind != lexer.EOF:
            self.pos += 1
        return tok

    def at(self, *texts: str) -> bool:
        return any(self.peek().is_(text) for text in texts)

    def accept(self, text: str) -> Optional[Token]:
        return self.next() if self.peek().is_(text) else None

    def report(self, code: str, message: str, loc: Loc, notes: Sequence[Note] = (), hint: Optional[str] = None) -> None:
        key = (loc.file, loc.line, loc.col)
        if key in self._reported:
            return
        self._reported.add(key)
        self.found.append(Diagnostic(code, message, loc, tuple(notes), hint))

    def fail(self, code: str, message: str, loc: Loc, notes: Sequence[Note] = (), hint: Optional[str] = None) -> _Fail:
        self.report(code, message, loc, notes, hint)
        return _Fail()

    def unexpected(self, expected: str, tok: Optional[Token] = None, hint: Optional[str] = None) -> _Fail:
        tok = tok or self.peek()
        if tok.kind == lexer.NAME and tok.text in _LATER:
            return self.later(tok)
        return self.fail("E0703", f"expected {expected}, found {tok.describe()}", tok.loc, hint=hint)

    def later(self, tok: Token) -> _Fail:
        return self.fail("E0812", f"{_LATER[tok.text]}; this version of ptmc does not support it", tok.loc)

    def expect(self, text: str, expected: Optional[str] = None) -> Token:
        if self.peek().is_(text):
            return self.next()
        raise self.unexpected(expected or f"`{text}`")

    def name(self, what: str = "a name") -> Token:
        tok = self.peek()
        if tok.kind == lexer.NAME and tok.text not in lexer.KEYWORDS:
            return self.next()
        if tok.kind == lexer.NAME and tok.text not in _LATER:
            raise self.fail("E0703", f"expected {what}, found keyword `{tok.text}`", tok.loc,
                            hint=f"`{tok.text}` is a keyword and cannot name anything")
        raise self.unexpected(what)

    # ---- recovery -------------------------------------------------------------

    def skip_statement(self) -> None:
        """Skip to the end of the statement that failed: see the module documentation."""
        depth = 0
        first = True
        while True:
            tok = self.peek()
            if tok.kind == lexer.EOF:
                return
            if depth == 0 and tok.is_(";"):
                self.next()
                return
            if depth == 0 and not first and tok.newline:
                return
            if tok.is_("}") and depth == 0:
                return
            first = False
            self.next()
            if tok.is_("{") or tok.is_("(") or tok.is_("["):
                depth += 1
            elif tok.is_("}") or tok.is_(")") or tok.is_("]"):
                depth = max(0, depth - 1)

    def skip_item(self) -> None:
        """Skip to the next item keyword at the start of a line, past the token that failed."""
        depth = 0
        first = True
        while True:
            tok = self.peek()
            if tok.kind == lexer.EOF:
                return
            if depth == 0 and not first and tok.newline and tok.kind == lexer.NAME and tok.text in _ITEMS:
                return
            first = False
            self.next()
            if tok.is_("{") or tok.is_("(") or tok.is_("["):
                depth += 1
            elif tok.is_("}") or tok.is_(")") or tok.is_("]"):
                depth = max(0, depth - 1)

    def separator(self) -> None:
        tok = self.peek()
        if tok.is_(";"):
            self.next()
        elif not (tok.is_("}") or tok.newline or tok.kind == lexer.EOF):
            raise self.fail("E0704", f"expected `;` or a new line after the statement, found {tok.describe()}",
                            tok.loc, hint="write one statement per line, or separate them with `;`")

    def braced(self, element: Callable[[], T]) -> Tuple[Tuple[T, ...], Token, Token]:
        """``{ element sep ... }`` with recovery inside the braces: the elements, the opening and the closing brace."""
        opening = self.expect("{")
        out: List[T] = []
        while True:
            tok = self.peek()
            if tok.is_("}"):
                return tuple(out), opening, self.next()
            if tok.kind == lexer.EOF:
                raise self.fail("E0703", "expected `}`, found the end of the file", tok.loc,
                                [Note("this `{` is not closed", opening.loc)])
            if tok.is_(";"):
                self.next()
                continue
            try:
                out.append(element())
                self.separator()
            except _Fail:
                self.skip_statement()

    # ---- items ----------------------------------------------------------------

    def file(self) -> s.File:
        items: List[s.Item] = []
        while self.peek().kind != lexer.EOF:
            tok = self.peek()
            try:
                if tok.is_("const"):
                    items.append(self.const())
                elif tok.is_("fn"):
                    items.append(self.fn())
                elif tok.is_("proc"):
                    items.append(self.proc())
                elif tok.is_("instance"):
                    items.append(self.instance())
                else:
                    raise self.unexpected("an item: `const`, `fn`, `proc` or `instance`")
            except _Fail:
                self.skip_item()
        return s.File(self.filename, tuple(items))

    def const(self) -> s.Const:
        kw = self.next()
        name = self.name()
        self.expect("=")
        return s.Const(name.text, name.loc, self.expr(), kw.loc)

    def params(self) -> Tuple[s.Param, ...]:
        self.expect("(")
        out: List[s.Param] = []
        while not self.at(")"):
            if self.at("bind"):
                self.report("E0812", f"{_LATER['bind']}; this version of ptmc does not support it", self.peek().loc)
                while not (self.at(",") or self.at(")") or self.peek().kind == lexer.EOF):
                    self.next()
            else:
                name = self.name("a parameter")
                self.expect(":")
                out.append(s.Param(name.text, self.type_ref(), name.loc))
            if not self.accept(","):
                break
        self.expect(")", "`,` or `)`")
        return tuple(out)

    def type_ref(self) -> s.TypeRef:
        tok = self.name("a type")
        args: Optional[List[s.TypeArg]] = None
        if self.peek().is_("<") and not self.peek().newline:
            self.next()
            args = []
            while not self.at(">"):
                start = self.peek()
                name = None
                if start.kind == lexer.NAME and self.peek(1).is_("="):
                    name = self.next().text
                    self.next()
                args.append(s.TypeArg(name, self.binary(_BITOR), start.loc))
                if not self.accept(","):
                    break
            self.expect(">", "`,` or `>`")
        return s.TypeRef(tok.text, None if args is None else tuple(args), tok.loc)

    def fn(self) -> s.Fn:
        kw = self.next()
        name = self.name("the name of the function")
        params = self.params()
        returns = self.type_ref() if self.accept("->") else None
        effects = self.effects() if self.peek().is_("!") else None
        body = self.block()
        return s.Fn(name.text, name.loc, params, returns, effects, body, kw.loc)

    def effects(self) -> s.Effects:
        bang = self.next()
        self.expect("{")
        items = {}
        locs: List[Tuple[str, Loc]] = []
        while not self.at("}"):
            key = self.peek()
            if not (key.kind == lexer.NAME and key.text in ("time", "words", "regs")):
                raise self.unexpected("`time`, `words` or `regs`")
            if key.text in items:
                raise self.fail("E0703", f"`{key.text}` is declared twice in the signature", key.loc)
            self.next()
            self.expect(":")
            if key.text == "time":
                lo = self.expr()
                hi = None
                is_open = False
                if self.accept(".."):
                    if self.at(",") or self.at("}"):
                        is_open = True
                    else:
                        hi = self.expr()
                items["time"] = s.TimeSpan(lo, hi, is_open, key.loc)
            elif key.text == "words":
                items["words"] = self.expr()
            else:
                self.expect("[")
                regs = []
                while not self.at("]"):
                    reg = self.name("a register")
                    regs.append(s.Name(reg.text, reg.loc))
                    if not self.accept(","):
                        break
                self.expect("]", "`,` or `]`")
                items["regs"] = tuple(regs)
            locs.append((key.text, key.loc))
            if not self.accept(","):
                break
        self.expect("}", "`,` or `}`")
        return s.Effects(items.get("time"), items.get("words"), items.get("regs"), bang.loc, tuple(locs))

    def proc(self) -> s.Proc:
        kw = self.next()
        name = self.name("the name of the proc")
        params = self.params()
        psc = self.expr() if self.accept("psc") else None
        where = None
        if self.accept("in"):
            # `tcm` and `ram` are names elsewhere, so they stay out of the keywords
            tok = self.peek()
            if tok.kind != lexer.NAME or tok.text not in s.PLACES:
                raise self.unexpected("`tcm` or `ram`", hint="a proc runs `in tcm` or `in ram`")
            where = self.next().text
        return s.Proc(name.text, name.loc, params, psc, self.block(), kw.loc, where)

    def instance(self) -> s.Instance:
        kw = self.next()
        name = self.name("the name of the instance")
        self.expect("=")
        proc = self.name("the proc of the instance")
        self.expect("(")
        bindings: List[s.Binding] = []
        while not self.at(")"):
            param = self.name("a parameter")
            self.expect("=")
            bindings.append(s.Binding(param.text, param.loc, self.binding()))
            if not self.accept(","):
                break
        self.expect(")", "`,` or `)`")
        core = None
        if self.peek().is_("on"):
            self.next()
            if not self.peek().is_("core"):
                raise self.unexpected("`core`")
            self.next()
            core = self.expr()
        return s.Instance(name.text, name.loc, proc.text, proc.loc, tuple(bindings), core, kw.loc)

    def binding(self) -> Union[s.Channels, s.Numbered]:
        tok = self.peek()
        if tok.is_("CH") and self.peek(1).is_("["):
            self.next()
            self.next()
            lo = self.expr()
            self.expect("..")
            hi = self.expr()
            self.expect("]")
            return s.Channels(lo, hi, tok.loc)
        match = _NUMBERED.match(tok.text) if tok.kind == lexer.NAME else None
        if match is None:
            raise self.unexpected("`CH[a..b]`, `CHn` or `EVTn`")
        self.next()
        kind, digits = match.group(1), match.group(2)
        stripped = digits.lstrip("0") or "0"
        if len(stripped) > 4:
            limit = (isa.CHANNELS if kind == "CH" else isa.EVENTS) - 1
            shown = digits if len(digits) <= 8 else digits[:8] + "..."
            raise self.fail("E0903", f"{kind}{shown} does not exist: the valid range is {kind}0..{kind}{limit}",
                            tok.loc)
        return s.Numbered(kind, int(stripped), tok.loc)

    # ---- statements -----------------------------------------------------------

    def block(self) -> s.Block:
        with self._nested(self.peek().loc):
            stmts, opening, closing = self.braced(self.stmt)
        return s.Block(stmts, opening.loc, closing.loc)

    def stmt(self) -> s.Stmt:
        tok = self.peek()
        word = tok.text if tok.kind == lexer.NAME else ""
        if word in _REMOVED or (word == "pub" and self.peek(1).is_("reg")):
            raise self.removed()
        if word == "pub" or (word == "let" and self.peek(2).is_(":")):
            return self.var_decl()
        if word == "loop":
            self.next()
            body = self.block()
            return s.Loop(body, self.expr() if self.accept("while") else None, tok.loc)
        if word == "repeat":
            self.next()
            count = self.expr()
            return s.Repeat(count, self.block(), tok.loc)
        if word == "if":
            return self.if_stmt()
        if word == "break":
            return s.Break(self.next().loc)
        if word == "continue":
            return s.Continue(self.next().loc)
        if word == "wait":
            return self.wait(tok.loc)
        if word == "let":
            self.next()
            name = self.name()
            self.expect("=")
            if self.at("wait"):
                value = self.wait(tok.loc)
            elif self.at("now"):
                value = s.Now(self.next().loc)
            else:
                value = self.expr()
            return s.Let(name.text, name.loc, value, tok.loc)
        if word == "static_assert":
            return self.static_assert()
        if word == "idle":
            self.next()
            return s.Idle(self.expr(), tok.loc)
        if word == "tick":
            self.next()
            effects, _opening, _closing = self.braced(self.effect)
            hold = self.expr() if self.accept("hold") else None
            return s.Tick(effects, hold, tok.loc)
        if word == "comptime":
            self.next()
            if self.at("for"):
                return self.comptime_for(tok.loc)
            if self.at("if"):
                return self.comptime_if(tok.loc)
            raise self.unexpected("`for` or `if`")
        if word == "hold":
            raise self.fail("E0703", "`hold` belongs to a `tick` or a `wait`", tok.loc,
                            hint="write `tick { ... } hold d`, or `idle d` for a step that does nothing")
        if word in lexer.KEYWORDS and word not in ("mem", "trigger", "pad"):
            raise self.unexpected("a statement")
        return self.effect()

    def var_decl(self) -> s.VarDecl:
        first = self.peek()
        pub = self.accept("pub") is not None
        self.expect("let")
        name = self.name("the name of the variable")
        if pub and not self.at(":"):
            raise self.fail("E0813", "`pub` goes with a variable, and a variable has a type", name.loc,
                            hint=f"`pub let {name.text}: u32` or `pub let {name.text}: u16`; `let` without a type "
                                 "names an instant, which the CPU cannot read")
        self.expect(":")
        kind = self.name("the type of the variable, `u32` or `u16`")
        place = None
        if self.accept("in"):
            place = self.name("a register: X, XH, XL, Y, YH, YL, A or B")
        value = self.expr() if self.accept("=") else None
        return s.VarDecl(name.text, name.loc, kind.text, kind.loc, None if place is None else place.text,
                         None if place is None else place.loc, pub, value, first.loc)

    def removed(self) -> _Fail:
        """E0823 for ``reg``, ``drop`` or ``using`` at the token ahead, with the form that replaces it."""
        start = self.peek()
        if start.is_("pub"):
            self.next()
        word = self.next()
        if word.text == "reg":
            name, colon, kind, keyword, place = (self.peek(ahead) for ahead in range(5))
            if name.kind == lexer.NAME and colon.is_(":") and kind.kind == lexer.NAME:
                fixed = f"; add `in {place.text}` only to fix its register" if (
                    keyword.is_("in") and place.kind == lexer.NAME) else ""
                hint = (f"declare a variable with `let`: `{'pub ' if start.is_('pub') else ''}let {name.text}: "
                        f"{kind.text}`{fixed}")
            else:
                hint = "declare a variable with `let NAME: TYPE`; add `in PLACE` only to fix its register"
        elif word.text == "drop":
            hint = "remove it: a variable gives up its register after its last use"
        else:
            place = self.peek()
            what = f"`using {place.text}`" if place.kind == lexer.NAME else "`using`"
            hint = f"remove {what}: the compiler borrows the register a store needs"
        return self.fail("E0823", f"`{word.text}` is not a keyword of this version of the language", word.loc,
                         hint=hint)

    def if_stmt(self) -> s.If:
        kw = self.next()
        with self._nested(kw.loc):
            cond = self.expr()
            then = self.block()
            orelse = None
            if self.accept("else"):
                if self.at("if"):
                    nested = self.if_stmt()
                    orelse = s.Block((nested,), nested.loc, nested.then.end)
                else:
                    orelse = self.block()
        return s.If(cond, then, orelse, kw.loc)

    def comptime_if(self, loc: Loc) -> s.ComptimeIf:
        self.next()
        with self._nested(loc):
            cond = self.expr()
            then = self.block()
            orelse = None
            if self.accept("else"):
                if self.at("comptime"):
                    start = self.next()
                    if not self.at("if"):
                        raise self.unexpected("`if`")
                    nested = self.comptime_if(start.loc)
                    orelse = s.Block((nested,), nested.loc, nested.then.end)
                elif self.at("if"):
                    raise self.fail("E0703", "the `else` of a `comptime if` is a block or another `comptime if`",
                                    self.peek().loc, hint="write `else comptime if`, or `else { if ... }` for a test "
                                    "at run time")
                else:
                    orelse = self.block()
        return s.ComptimeIf(cond, then, orelse, loc)

    def comptime_for(self, loc: Loc) -> s.ComptimeFor:
        self.next()
        var = self.name("the variable of the loop")
        self.expect("in")
        lo = self.expr()
        self.expect("..")
        hi = self.expr()
        body = self.block()
        return s.ComptimeFor(var.text, var.loc, lo, hi, body, loc, body.end)

    def wait(self, loc: Loc) -> s.Wait:
        kw = self.next()
        until = self.expr()
        hold = self.expr() if self.accept("hold") else None
        return s.Wait(until, hold, loc, kw.loc)

    def static_assert(self) -> s.StaticAssert:
        kw = self.next()
        self.expect("(")
        self.expect("now", "`now - t`, the cycles since the instant `t`")
        self.expect("-", "`-` in `now - t`")
        since = self.name("an instant")
        rel = self.peek()
        if not (rel.is_("==") or rel.is_(">=") or rel.is_("<=")):
            raise self.unexpected("`==`, `>=` or `<=`")
        self.next()
        bound = self.expr()
        self.expect(")")
        return s.StaticAssert(since.text, since.loc, rel.text, bound, kw.loc)

    def effect(self) -> s.Effect:
        start = self.peek()
        target = self.postfix()
        if any(self.peek().is_(op) for op in _ASSIGN):
            op = self.next().text
            made: s.Effect = s.Assign(target, op, self.expr(), start.loc)
        elif isinstance(target, s.Call):
            made = s.CallStmt(target, start.loc)
        else:
            raise self.unexpected("an assignment or a call")
        if self.at("using"):
            raise self.removed()
        return made

    # ---- expressions ----------------------------------------------------------

    def expr(self) -> s.Expr:
        with self._nested(self.peek().loc):
            return self.binary(0)

    def binary(self, level: int) -> s.Expr:
        if level == len(_LEVELS):
            return self.unary()
        ops = _LEVELS[level]
        left = self.binary(level + 1)
        while self.peek().kind == lexer.PUNCT and self.peek().text in ops:
            op = self.next()
            right = self.binary(level + 1)
            left = s.Binary(op.text, left, right, left.loc, op.loc)
            if level == _COMPARE:
                if self.peek().kind == lexer.PUNCT and self.peek().text in ops:
                    raise self.fail("E0703", f"comparisons do not chain: `{self.peek().text}` follows a comparison",
                                    self.peek().loc, hint="combine two comparisons with `&&`")
                break
        return left

    def unary(self) -> s.Expr:
        tok = self.peek()
        if tok.kind == lexer.PUNCT and tok.text in ("-", "!", "~"):
            self.next()
            with self._nested(tok.loc):
                return s.Unary(tok.text, self.unary(), tok.loc)
        return self.postfix()

    def postfix(self) -> s.Expr:
        expr = self.primary()
        while not self.peek().newline:
            tok = self.peek()
            if tok.is_("["):
                self.next()
                index = self.expr()
                self.expect("]")
                expr = s.Index(expr, index, expr.loc)
            elif tok.is_("."):
                self.next()
                member = self.peek()
                if member.kind != lexer.NAME:
                    raise self.unexpected("a name after `.`")
                self.next()
                expr = s.Member(expr, member.text, expr.loc, member.loc)
            elif tok.is_("("):
                self.next()
                args = []
                while not self.at(")"):
                    args.append(self.expr())
                    if not self.accept(","):
                        break
                self.expect(")", "`,` or `)`")
                expr = s.Call(expr, tuple(args), expr.loc)
            elif tok.is_("--"):
                self.next()
                expr = s.Decrement(expr, expr.loc)
            else:
                break
        return expr

    def primary(self) -> s.Expr:
        tok = self.peek()
        if tok.kind == lexer.NUMBER:
            self.next()
            return s.Number(tok.value, tok.suffix, tok.text, tok.loc)
        if tok.kind == lexer.NAME:
            if tok.text in ("true", "false"):
                self.next()
                return s.Bool(tok.text == "true", tok.loc)
            if tok.text == "now":
                self.next()
                return s.Now(tok.loc)
            if tok.text == "mem":
                self.next()
                self.expect("[")
                address = self.expr()
                self.expect("]")
                return s.Mem(address, tok.loc)
            if tok.text in lexer.KEYWORDS and tok.text not in ("trigger", "pad"):
                raise self.unexpected("an expression")
            self.next()
            return s.Name(tok.text, tok.loc)
        if tok.is_("("):
            self.next()
            first = self.expr()
            if not self.accept(","):
                self.expect(")")
                return first
            items = [first]
            while not self.at(")"):
                items.append(self.expr())
                if not self.accept(","):
                    break
            self.expect(")", "`,` or `)`")
            return s.Group(tuple(items), tok.loc)
        raise self.unexpected("an expression")


def parse(text: str, file: str) -> Tuple[s.File, List[Diagnostic]]:
    """The syntax tree of ``text`` and every lexical and syntax error found in it.

    The tree holds what could be read; it is complete only when no error was found.
    """
    toks, found = lexer.tokens(text, file)
    parser = _Parser(toks, file)
    tree = parser.file()
    return tree, sorted(found + parser.found, key=lambda diagnostic: (diagnostic.loc.line, diagnostic.loc.col))
