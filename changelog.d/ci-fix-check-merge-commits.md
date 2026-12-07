### Notes

- **Upstream's branch-conventions check no longer runs on this fork's pull requests.** Its `check-merge-commits` job failed on every pull request here before checking anything (git refused the checkout in its container as "dubious ownership"), and its rules do not fit this fork's commit and release conventions. Upstream ArduPilot has run it only in its own repository since April 2026
