"""Turn the saved commands or your own benchmark traces into an offline viewer."""
import argparse
import json
from pathlib import Path
from benchmark import World, ROOT, digest


def replay(r):
    w = World(r["initial"])
    frames = []
    for a in [None] + r["actions"]:
        if a is not None:
            if w.success() or w.k >= w.scene["limit"]:
                raise ValueError("Past end of episode")
            w.step(a)
        o = w.obs()
        frames.append(
            [
                [round(q, 5) for q in x]
                for x in [o["robot"][:2]] + [b["state"][:3] for b in o["objects"]]
            ]
        )
    if (
        digest(o) != r["final_sha256"]
        or w.k != r["steps"]
        or w.success() != (r["result"] == "success")
    ):
        raise ValueError("Invalid trace")
    return dict(
        label=r["label"], initial=r["initial"], frames=frames, result=r["result"]
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("traces", nargs="*", type=Path)
    ap.add_argument("--out", type=Path, default=Path("viewer.html"))
    args = ap.parse_args()
    if args.traces:
        if len(args.traces) != 2:
            ap.error("Supply two saved traces to compare.")
        items = [dict(json.loads(t.read_text()), label=t.stem) for t in args.traces]
        cases = [
            dict(
                title="Your replay",
                description="Each command lasts 0.2 seconds.",
                id="custom",
                items=items,
            )
        ]
    else:
        cases = json.loads((ROOT / "results/examples.json").read_text())
    for case in cases:
        case["items"] = [replay(r) for r in case["items"]]
    template = (ROOT / "docs/template.html").read_text()
    payload = json.dumps(cases, separators=(",", ":")).replace("<", "\\u003c")
    args.out.write_text(template.replace("/*CASES*/", payload))


if __name__ == "__main__":
    main()
