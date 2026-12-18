"""Stand-in for build123d when only the layout numbers are needed (bake
scripts). Any CAD call raises; importing names works."""


class _Missing:
    def __init__(self, name):
        self._n = name

    def __call__(self, *a, **k):
        raise RuntimeError(f"build123d.{self._n} is a stub (bake only needs numbers)")

    def __getattr__(self, k):
        return _Missing(f"{self._n}.{k}")


def __getattr__(name):
    return _Missing(name)
