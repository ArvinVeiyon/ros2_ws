"""What exactly did the operator accept? (Codex 2026-12-25, F3.) Pure files, no ROS.

`tools/map_job.py accept` stores ONE record in <map>.reloc.json, "accepted_revision": the sha256 of the four files that make a
map: db (RTAB-Map), image, yaml (scale and origin) and zones. The nav manager compares it with what is really loaded, before
Start and all the time while driving. Nothing recorded, unreadable or different = no driving. Showing the position needs none of it.
"""
import hashlib

KEYS = ('db_sha256', 'image_sha256', 'yaml_sha256', 'zones_sha256')


def sha(path):
    """sha256 of a file, or None if it cannot be read."""
    h = hashlib.sha256()
    try:
        with open(path, 'rb') as f:
            for b in iter(lambda: f.read(1 << 20), b''):
                h.update(b)
    except OSError:
        return None
    return h.hexdigest()


def exported(folder, name):
    """The three files beside the map picture."""
    return {'image_sha256': sha(f'{folder}/{name}.png'), 'yaml_sha256': sha(f'{folder}/{name}.yaml'),
            'zones_sha256': sha(f'{folder}/nogo.json')}


def problem(accepted, **loaded):
    """accepted = the record; loaded = the sha256 of what is in use, all four -> why it may not drive, or None."""
    if not isinstance(accepted, dict) or not all(isinstance(accepted.get(k), str) and len(accepted[k]) == 64 for k in KEYS):
        return 'map_not_accepted'
    if not all(loaded.get(k) for k in KEYS):
        return 'map_not_verified'
    bad = [k for k in KEYS if accepted[k] != loaded[k]]
    return None if not bad else 'zones_changed_since_accept' if bad == ['zones_sha256'] else 'map_changed_since_accept'


def ident(accepted):
    """One short name for the record: a plan belongs to it."""
    if problem(accepted, **(accepted if isinstance(accepted, dict) else {})):
        return None
    return hashlib.sha256('|'.join(accepted[k] for k in KEYS).encode()).hexdigest()[:16]
