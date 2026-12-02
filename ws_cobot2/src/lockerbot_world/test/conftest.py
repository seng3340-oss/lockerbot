import os

# Tests use the fast built-in OWL-RL rules; test_reasoning compares them with the full owlrl closure.
os.environ.setdefault("LOCKERBOT_REASONER", "rules")
