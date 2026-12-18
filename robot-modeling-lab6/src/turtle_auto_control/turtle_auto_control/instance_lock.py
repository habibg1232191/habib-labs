"""Блокировка одновременного запуска в одном домене ROS."""

import fcntl
import os


class AlreadyRunning(RuntimeError):
    """Экземпляр уже работает в том же домене."""


def acquire_instance_lock(name):
    """Удерживает блокировку, пока открыт возвращённый файл."""
    domain = int(os.environ.get('ROS_DOMAIN_ID') or '0')
    lock = open(f'/tmp/turtle_auto_control.{name}.{domain}.lock', 'a', encoding='utf-8')
    try:
        # Файл остаётся на месте, чтобы все процессы блокировали один inode.
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise AlreadyRunning(
            f'{name} уже запущен в домене ROS {domain}.') from None
    except OSError:
        lock.close()
        raise
    return lock
