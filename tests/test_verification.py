"""E0 verification. So far only the ground-truth check; the rest comes with stage 2."""
import ast

from forestsim.config import ROOT

ALLOWED = {"numpy", "scipy", "sklearn", "open3d", "dataclasses", "geometry", "config"}


def test_pipeline_cannot_reach_ground_truth():
    """Pipeline files may import only general libraries, zone geometry, config and each other."""
    folder = ROOT / "forestsim" / "pipeline"
    own = {p.stem for p in folder.glob("*.py")}
    for path in folder.glob("*.py"):
        text = path.read_text(encoding="utf-8")
        for node in ast.walk(ast.parse(text)):
            names = [a.name for a in node.names] if isinstance(node, (ast.Import, ast.ImportFrom)) else []
            if isinstance(node, ast.ImportFrom) and node.module:
                names = [node.module]
            for n in names:
                top = n.removeprefix("forestsim.").removeprefix("pipeline.").split(".")[0]
                assert top in ALLOWED | own, f"{path.name} imports {n}"
        for word in ("true_", "hit_id", "nominal_dbh", "np.load", "open("):
            assert word not in text, f"{path.name} mentions {word}"
