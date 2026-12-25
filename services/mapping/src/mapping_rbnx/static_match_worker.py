"""Private CPU worker; inputs are created only by the parent localizer."""
import pickle
import sys
from .global_match import global_scan_match


def main():
    with open(sys.argv[1], 'rb') as source:
        grid, scan, offset, budget = pickle.load(source)
    result = global_scan_match(grid, scan, sensor_xy=offset, fine_candidate_budget=budget)
    with open(sys.argv[2], 'wb') as destination:
        pickle.dump(result, destination)


if __name__ == '__main__':
    main()
