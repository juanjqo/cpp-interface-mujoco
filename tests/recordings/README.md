# Recordings of other versions

The test `recordings_of_other_versions` replays every `.mjrec` of this folder, to know if a change of the library, or a new version
of MuJoCo, breaks the files that the users already have. Do not replace them: add new ones.

| File | What it has |
|---|---|
| `dodge_ball_<version>.mjrec` | The first 1.8 s of the example [`dodge_ball`](../../examples/dodge_ball.cpp): a humanoid, nine balls and their trails |
| `program_<version>.mjrec` | What a program can add: reference frames, trajectories, plots and messages (`write_recording()` of the tests) |

When the format or the version of MuJoCo changes, add the file of the last version **before** the change (from the root of the
repository, with the tests built):

```shell
cd build/tests/models
../test_interface write_recording ../../../tests/recordings/program_<version>.mjrec
```
