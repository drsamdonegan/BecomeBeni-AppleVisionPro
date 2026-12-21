# Contributing to BecomeBeni

Thanks for helping. Issues and pull requests are welcome.

- **Safety first.** Changes that touch driving, moves or the safety stops need tests, and a note
  in the pull request on how you checked them (practice mode, and a supervised run on a real
  Beni if you have one). Do not weaken a stop without saying why.
- **Run the tests** before opening a pull request:
  ```sh
  cd bridge && .venv/bin/python -m pytest -q
  cd apple/BeniCore && swift test
  ```
  and make sure the app still builds for the visionOS simulator (see the README).
- **Keep it private.** Never commit pairing files (`~/.config/beni-fpv/`), keys, Wi-Fi details,
  device ids, your Apple team id, run reports, logs or audio recordings.
- **Stock firmware only.** BecomeBeni talks to Beni's unmodified firmware. Changes that flash or
  modify the robot are out of scope.
- By contributing you agree that your contribution is licensed under the Apache License 2.0.

BecomeBeni is not affiliated with Mondo Robotics. Please don't contact Mondo about this project.
