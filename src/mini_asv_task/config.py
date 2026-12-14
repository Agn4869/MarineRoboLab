"""Named, reproducible controller variants for the MiniASV benchmark."""
from dataclasses import asdict
from functools import partial
import json

from .course import MODEL
from .methods import MPCConfig, RateADRC, RatePID, Rudder, Shooting


def unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate config key: {key}")
        result[key] = value
    return result


def configure(path=None, overrides=()):
    specs = (json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=unique)
             if path else {k: {"type": k} for k in ("PID", "ADRC", "MPC")})
    if not isinstance(specs, dict) or not specs:
        raise ValueError("Expected a nonempty object of named controllers")
    for name, spec in specs.items():
        if not name.strip() or name in ("TD3", "LSTM-MPC") or not isinstance(spec, dict):
            raise ValueError(f"Invalid or reserved controller name: {name}")
    for override in overrides:
        target, value = override.split("=", 1)
        name, key = target.rsplit(".", 1)
        if name not in specs or key == "type":
            raise ValueError(f"Unknown controller or invalid override: {target}")
        specs[name][key] = json.loads(value)
    methods, resolved = {}, {}
    for name, spec in specs.items():
        kind = spec.pop("type", None)
        try:
            methods[name], resolved[name] = controller_factory(kind, spec)
        except ValueError as exc:
            raise ValueError(f"{name}: {exc}") from exc
    return methods, resolved


def controller_factory(kind, params, *, model=MODEL):
    """Resolve the same gains for direct calls and the batch command."""
    if kind not in ("PID", "ADRC", "MPC"):
        raise ValueError("expected type PID, ADRC or MPC")
    cls = {"PID": RatePID, "ADRC": RateADRC, "MPC": MPCConfig}[kind]
    try:
        config = cls(**params)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(str(exc)) from exc
    factory = partial(Shooting, config=config, model=model) if kind == "MPC" else partial(cls, **params)
    return lambda: Rudder(factory()), {"type": kind, **asdict(config)}
