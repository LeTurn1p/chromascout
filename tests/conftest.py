"""Shared test setup: the robot code lives in robot/ and is imported as plain modules."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "robot"))
sys.path.insert(0, os.path.join(HERE, "sim"))
