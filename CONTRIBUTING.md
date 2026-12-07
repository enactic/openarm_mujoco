# How to contribute

## Did you find a bug?

Please report it to [GitHub Issues](https://github.com/enactic/openarm_mujoco/issues/new?template=1-bug-report.yml)!

## Did you have a feature request?

Please share it to [GitHub Issues](https://github.com/enactic/openarm_mujoco/issues/new?template=2-feature-request.yml)!

## Did you write a patch?

Please open a pull request with it!

Please make sure to review [our license](LICENSE) before you open a pull request.

From the repository root, in a Python virtual environment, run the native launcher tests:

```sh
python -m pip install -e .
python -m unittest discover -s tests -v
```

For Web or scene changes, also run the [Node and browser tests](web/README.md#tests).
Mesh regeneration and release instructions are in the [development guide](dev/README.md).

## Others?

Please share it on [Discord](https://discord.gg/FsZaZ4z3We) or [GitHub Discussions](https://github.com/enactic/openarm_mujoco/discussions)!
