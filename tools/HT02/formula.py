import math,ast,operator
def calculate(model):
    """Evaluate the small arithmetic grammar without executing source text."""
    params = model['example_inputs']
    binary = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
              ast.Div: operator.truediv, ast.Pow: operator.pow}
    functions = {name: getattr(math, name) for name in
                 ('sin', 'cos', 'tan', 'radians', 'degrees', 'atan')}

    def visit(node):
        if isinstance(node, ast.Constant) and type(node.value) in (int, float):
            return float(node.value)
        if isinstance(node, ast.Name):
            return float(params[node.id])
        if isinstance(node, ast.BinOp) and type(node.op) in binary:
            return binary[type(node.op)](visit(node.left), visit(node.right))
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                len(node.args) == 1 and not node.keywords):
            return functions[node.func.id](visit(node.args[0]))
        raise ValueError('Unsupported expression in ' + model['id'])

    return visit(ast.parse(model['expression'], mode='eval').body)


