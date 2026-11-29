"""Check that the editor's HAL autocomplete only offers functions the exercise HAL defines.

The snippets in react_frontend/src/constants/hal_gui_snippets.tsx are kept by hand,
so they can drift when a HAL function is removed or renamed. A stale entry makes the
editor suggest a call that fails with AttributeError when the student runs it.

HAL.py files import rclpy and ROS message packages, so they are read with ast
instead of being imported.
"""

import ast
import re
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SNIPPETS_FILE = (
    REPO_ROOT / "react_frontend" / "src" / "constants" / "hal_gui_snippets.tsx"
)
EXERCISES_DIR = REPO_ROOT / "exercises"

# A top-level key of the snippet object, e.g. "  _laser_mapping: {"
EXERCISE_KEY = re.compile(r"^  _([A-Za-z0-9_]+): \{", re.MULTILINE)
# A snippet label, e.g. 'label: "getImage(\'left\')"' -> "getImage"
LABEL_NAME = re.compile(r'label:\s*"([A-Za-z_][A-Za-z0-9_]*)')


def hal_snippets_by_exercise():
    """Return {exercise_id: [HAL function names offered by the editor]}."""
    text = SNIPPETS_FILE.read_text(encoding="utf-8")
    keys = list(EXERCISE_KEY.finditer(text))
    result = {}
    for i, key in enumerate(keys):
        end = keys[i + 1].start() if i + 1 < len(keys) else len(text)
        block = text[key.end() : end]
        hal_part = block.split("webgui:", 1)[0]
        result[key.group(1)] = LABEL_NAME.findall(hal_part)
    return result


def module_level_names(path):
    """Return the names a module defines at top level (functions, classes,
    assignments and imports), without importing it."""
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    names = set()
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            names.add(node.name)
        elif isinstance(node, (ast.Assign, ast.AnnAssign)):
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
            for target in targets:
                if isinstance(target, ast.Name):
                    names.add(target.id)
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            for alias in node.names:
                names.add((alias.asname or alias.name).split(".")[0])
    return names


SNIPPETS = hal_snippets_by_exercise()


def test_snippet_file_was_parsed():
    # Guard against the regexes silently matching nothing after a format change.
    assert len(SNIPPETS) > 10
    assert any(SNIPPETS.values())


@pytest.mark.parametrize("exercise", sorted(SNIPPETS))
def test_hal_snippets_exist_in_hal(exercise):
    offered = SNIPPETS[exercise]
    if not offered:
        pytest.skip("no HAL snippets for this exercise")

    hal_file = EXERCISES_DIR / exercise / "python_template" / "HAL.py"
    assert (
        hal_file.is_file()
    ), f"{exercise}: editor offers HAL snippets but {hal_file} does not exist"

    missing = sorted(set(offered) - module_level_names(hal_file))
    assert not missing, (
        f"{exercise}: the editor autocomplete offers HAL functions that "
        f"exercises/{exercise}/python_template/HAL.py does not define: {missing}"
    )
