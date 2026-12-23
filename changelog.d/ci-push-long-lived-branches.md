### Changed

- **A push to a topic branch no longer runs every build and test twice.** The inherited workflows
  run on a push only on `main`, `development`, `master` and the version branches; a topic branch
  is tested by its pull request.
