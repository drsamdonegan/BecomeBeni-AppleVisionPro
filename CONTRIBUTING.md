# Contributing to BecomeBeni

Thanks for helping. Issues, ideas and pull requests are welcome. Please follow the
[Code of Conduct](CODE_OF_CONDUCT.md).

## Before you start

- For anything bigger than a small fix, open an issue or a Discussion first so we can agree on the
  approach.
- **Safety first.** Changes to driving, moves or the stops need tests, and the pull request should
  say how you checked them: the unit tests, the stand-in Beni check, and a supervised run on a real
  Beni if you have one. Do not weaken a stop without saying why.
- **Stock firmware only.** BecomeBeni talks to Beni's unmodified firmware. Changes that flash or
  modify the robot are out of scope.

## Run the checks

```sh
swift test --package-path apple/BeniCore
sh integration/beni-link-loopback.sh /tmp/beni-link
cd bridge && .venv/bin/python -m pytest -q
```

and make sure the app still builds for the visionOS simulator (see the README). CI runs the same
checks on every pull request, including from forks; it needs no secrets.

## Keep it private

Never commit or paste pairing files (`~/.config/beni-fpv/`), keys, Wi-Fi details, device ids, your
Apple team id, flight logs with personal details, or audio recordings. Security problems: see
[SECURITY.md](SECURITY.md).

## Licence

By contributing you agree that your contribution is licensed under the Apache License 2.0.

BecomeBeni is not affiliated with Mondo Robotics. Please don't contact Mondo about this project.
