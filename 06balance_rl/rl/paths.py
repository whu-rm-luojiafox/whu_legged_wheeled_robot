from pathlib import Path
import sys

RL = Path(__file__).resolve().parent
PROJECT = RL.parent
SHARED = PROJECT / 'simulation'
sys.path.insert(0, str(SHARED))
