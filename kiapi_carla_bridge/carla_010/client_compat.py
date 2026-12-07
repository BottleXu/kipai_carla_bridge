"""
CARLA UE5 Python client compatibility for the carla_010 code path.

Accepts 0.10.x and 1.x (CARLA 1.0 is the UE5.8 successor to 0.10.0). Nightly/source builds may
append a commit suffix (e.g. 1.0-82c52a7c2); that is stripped before the check.
"""

INSTALL_HINT = 'install_carla_client.sh 1.0 <carla-1.0-*.whl>  (or 0.10.0 <carla-0.10.0-*.whl>)'


def client_version_base(version):
    """Strip a trailing '-<commit>' from get_client_version() / get_server_version()."""
    text = str(version or '').strip()
    return text.split('-', 1)[0] if text else ''


def is_ue5_client(version):
    """True if version is the UE5 line used by carla_010 (0.10.x or 1.x)."""
    base = client_version_base(version)
    return base.startswith('0.10') or base.startswith('1.')


def ue5_client_error(version, what='this node'):
    """Message when the installed client is not the UE5 line."""
    return ("installed carla Python client is {}, {} needs 0.10.x or 1.x: run {}".format(
        version, what, INSTALL_HINT))
