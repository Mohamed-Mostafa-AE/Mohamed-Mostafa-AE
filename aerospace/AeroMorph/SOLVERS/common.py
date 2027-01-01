from pathlib import Path
import json, numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "RESULTS"
OUT.mkdir(exist_ok=True)


def save(name, data):
    def convert(x):
        if isinstance(x, np.ndarray):
            return x.tolist()
        if isinstance(x, np.generic):
            return x.item()
        raise TypeError(type(x))

    (OUT / (name + ".json")).write_text(
        json.dumps(data, default=convert, indent=2, allow_nan=False)
    )


def check(name, actual, threshold, passed):
    return dict(
        name=name, actual=float(actual), criterion=threshold, pass_=bool(passed)
    )
