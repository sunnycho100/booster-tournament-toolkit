"""btt selfcheck [COMPONENT ...]: run each component's unit tests (stdlib unittest, CPU only, no network).

Each component has one test module, btt.<component>.tests.test_<component>."""
import sys
import unittest

COMPONENTS = ('replay', 'injector', 'surrogate', 'behaviour')


def main(argv=None):
    names = [a for a in (argv or []) if a in COMPONENTS] or list(COMPONENTS)
    failed = []
    for c in names:
        print(f'== {c}', flush=True)
        suite = unittest.defaultTestLoader.loadTestsFromName(f'btt.{c}.tests.test_{c}')
        res = unittest.TextTestRunner(verbosity=1, stream=sys.stdout).run(suite)
        if not res.wasSuccessful():
            failed.append(c)
    print('selfcheck', 'FAILED: ' + ', '.join(failed) if failed else 'ok: ' + ', '.join(names))
    return 1 if failed else 0
