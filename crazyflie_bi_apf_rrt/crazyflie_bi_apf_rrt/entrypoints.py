"""Console entry points for the two missions in single/multi modes."""

from .mission import run


def stop_single():
    """Stop one vehicle before the obstacle, hover five seconds, and land."""
    run('stop', 'single')


def stop_multi():
    """Stop a formation before the obstacle, hover five seconds, and land."""
    run('stop', 'multi')


def avoid_single():
    """Fly one vehicle around the configured static obstacle."""
    run('avoid', 'single')


def avoid_multi():
    """Fly a formation around the configured static obstacle."""
    run('avoid', 'multi')
