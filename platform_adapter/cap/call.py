"""Send one request to a live bridge, for sensor inspection and smoke tests."""
import argparse
import json
from platform_adapter.cap.client import RobotAPI


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--exchange', required=True)
    parser.add_argument('operation')
    parser.add_argument('--args', default='{}')
    args = parser.parse_args()
    print(json.dumps(RobotAPI(args.exchange).call(args.operation, **json.loads(args.args)), indent=2))
