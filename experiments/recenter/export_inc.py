"""Write build/recenter.inc from the frozen results/models.json without refitting.

fit.py refits the models (and needs scikit-learn); running it again would
overwrite results/models.json. This only re-exports the frozen weights.
Run from experiments/recenter:  python3 export_inc.py
"""
import json
from pathlib import Path

root = Path(__file__).resolve().parent
src = (root / "fit.py").read_text()
src = src.replace("from sklearn.ensemble import HistGradientBoostingRegressor", "")
src = src.split("if __name__=='__main__':")[0]
ns = {"__file__": str(root / "fit.py")}
exec(compile(src, "fit.py", "exec"), ns)
ns["export"](json.loads((root / "results" / "models.json").read_text()))
print("wrote", root / "build" / "recenter.inc")
