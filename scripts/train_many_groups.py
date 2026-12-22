"""Train shared camera/group heads with linear pooling and service fairness."""
from group_selection_training import main

if __name__ == '__main__':
    main('oldest_first', scalable=True)
