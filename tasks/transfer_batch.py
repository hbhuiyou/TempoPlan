"""Run local frozen-code tests using the shared experiment lifecycle."""
import argparse
from tasks import transfer_console as console


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('layout', nargs='?', type=int)
    args, options = parser.parse_known_args()
    if args.layout is None:
        console.main(['status', *options])
    else:
        layout = 'test_' + str(args.layout)
        console.main(['test', layout, *options])


if __name__ == '__main__':
    main()
