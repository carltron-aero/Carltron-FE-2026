"""Check the extracted original mission before using the Simulink plant."""
import json
from pathlib import Path
from mission_bridge import inspect


if __name__ == "__main__":
    directory = Path(__file__).resolve().parent
    settings = dict(direction="COUNTER", slot="right_60_50", color="GREEN", speed=.7, silence=(0, 0))
    result = inspect(directory, json.dumps(settings))
    (directory / "original-plant-score.json").write_text(result, encoding="utf-8")
    print(result)
