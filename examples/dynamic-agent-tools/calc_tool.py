"""Calculator tool — dynamically added to extend agent capabilities.

Evaluates simple math expressions from tool requests.
"""

import ast
import json
import logging
import operator

import pyarrow as pa
from dora import Node

# Only these operators are evaluated. `**` is left out on purpose: an
# expression like `9 ** 9 ** 9` would block the node for a very long time.
_BINARY_OPS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.FloorDiv: operator.floordiv,
    ast.Mod: operator.mod,
}
_UNARY_OPS = {
    ast.UAdd: operator.pos,
    ast.USub: operator.neg,
}


def evaluate(expression):
    """Evaluate an arithmetic expression such as `2 + 3` or `-(42 * 7) / 2`.

    Walks the parsed syntax tree and accepts only int and float literals,
    `+ - * / // %` and unary `+ -`; anything else (names, calls,
    attributes, strings) raises ValueError, so the input is never executed.
    """
    return _evaluate_node(ast.parse(expression, mode="eval").body)


def _evaluate_node(node):
    if isinstance(node, ast.Constant) and type(node.value) in (int, float):
        return node.value
    if isinstance(node, ast.BinOp) and type(node.op) in _BINARY_OPS:
        left = _evaluate_node(node.left)
        right = _evaluate_node(node.right)
        return _BINARY_OPS[type(node.op)](left, right)
    if isinstance(node, ast.UnaryOp) and type(node.op) in _UNARY_OPS:
        return _UNARY_OPS[type(node.op)](_evaluate_node(node.operand))
    raise ValueError(f"unsupported expression element: {type(node).__name__}")


def main():
    node = Node()
    logging.info("Calculator tool started (dynamically added)")

    for event in node:
        if event["type"] == "INPUT":
            values = event["value"].to_pylist()
            for v in values:
                try:
                    request = json.loads(v)
                except json.JSONDecodeError:
                    continue

                if request.get("tool") == "calc":
                    expression = request.get("expression", "0")
                    try:
                        result = evaluate(expression)
                    except (ValueError, TypeError, SyntaxError, ZeroDivisionError) as e:
                        result = f"error: {e}"

                    response = json.dumps({
                        "tool": "calc",
                        "expression": expression,
                        "result": str(result),
                    })
                    node.send_output("response", pa.array([response]))
                    logging.info("Calc: %s = %s", expression, result)

        elif event["type"] == "STOP":
            break


if __name__ == "__main__":
    main()
