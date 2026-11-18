"""Run local frozen-code tests using the shared experiment lifecycle."""
import argparse
from tasks import thermal_console_v2 as console


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('layout', nargs='?', type=str)
    args, options = parser.parse_known_args()
    if args.layout is None:
        console.main(['status', *options])
    else:
        layout = args.layout
        console.main(['test', layout, *options])


if __name__ == '__main__':
    main()
