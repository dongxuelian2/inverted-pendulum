from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent/"shared"/"trajectory_lab"))

from support import serve
from visuals import simulate

if __name__ == "__main__":
    serve(HERE, simulate)
