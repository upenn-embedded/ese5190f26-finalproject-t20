# Contributing to DeskDozer

This is how the three of us get changes into this repository. It applies to everything, and most of all to code.

## The three rules

1. `main` always holds working code. Nobody commits or pushes to `main` directly.
2. Every change starts on your own branch, created from the latest `main`.
3. A change reaches `main` only through a pull request that another team member has approved.

## Workflow

### 1. Start from the latest `main`

```bash
git checkout main
git pull origin main
```

### 2. Create your branch

```bash
git checkout -b feature/encoder-driver
```

Name the branch `<type>/<short-description>`, in lowercase with hyphens.

| Type       | Use it for                           | Example                     |
| ---------- | ------------------------------------ | --------------------------- |
| `feature/` | New functionality                    | `feature/encoder-driver`    |
| `fix/`     | A bug fix                            | `fix/cliff-threshold`       |
| `docs/`    | README, images, sprint review notes  | `docs/sprint-review-1`      |

Keep one feature per branch, and keep branches short. A branch that lives for more than a few days drifts away from `main` and gets harder to merge.

### 3. Commit your work

```bash
git add src/encoder.c src/encoder.h
git commit -m "Add quadrature decoding for both wheel encoders"
```

Commit small, working steps. Write the message so a teammate can tell what changed without opening the diff.

### 4. Push the branch

```bash
git push -u origin feature/encoder-driver
```

After the first push, plain `git push` is enough.

### 5. Open a pull request

On GitHub, open a pull request from your branch into `main`. In the description, say:

- what the change does
- how you tested it (on the robot, on the bench, or not yet, and why)
- which requirement it works toward, if any (for example SRS-02 or HRS-03)

Then request a review from a teammate. See [Who reviews what](#who-reviews-what).

If the work is not finished but you want early feedback, open it as a draft pull request.

### 6. Get it approved

A pull request needs at least one approval from a team member other than its author. Every low-level driver must be reviewed by a second team member, as we committed to in the proposal.

When the reviewer asks for changes, commit the fixes to the same branch and push. The pull request updates itself. Do not open a new one.

### 7. Merge

Once it is approved, the author merges it with the **Merge pull request** button, then deletes the branch on GitHub. Use the default merge, not squash, so each person's commits stay visible in the history.

### 8. Update your local copy

```bash
git checkout main
git pull origin main
git branch -d feature/encoder-driver
```

## Keeping your branch up to date

If `main` has moved while you were working, bring those changes into your branch before you ask for review:

```bash
git fetch origin
git merge origin/main
```

If Git reports conflicts, open each conflicted file, keep the right lines, then:

```bash
git add <the files you fixed>
git commit
```

Build and test again before you push. If the conflict is in code a teammate wrote, ask them before you choose which version to keep.

## Before you open a pull request with code

- **It builds.** The firmware compiles for the AVR128DB48 with no errors and no new warnings.
- **It was tested.** Run it on the hardware it touches. If you could not, say so in the pull request.
- **It is formatted.** Run the repository's `.clang-format` on every C file you changed, either with `clang-format -i path/to/file.c` or with **Format Document** in VS Code. The Arduino sketches have their own `.clang-format` next to the `.ino` file, which keeps Arduino prototype generation working. App code is formatted with `npm run format` in `app/`.
- **It is bare-metal C.** Drivers are written at the register level, with no external libraries. Lab-provided code may be reused. Name the source in the pull request when you do.
- **No build output.** Do not commit `.hex`, `.elf`, `.o` files or `build/`, `Debug/` and `Release/` folders. The `.gitignore` already covers them, so do not force-add them.
- **No secrets.** Do not commit Wi-Fi names and passwords or any other credentials. Keep them in a local file that is not tracked.
- **It stays on topic.** One pull request does one thing. Do not mix a new driver with unrelated reformatting.

## Reviewing a pull request

When a teammate asks for your review:

1. Read the whole diff, not only the description.
2. Check out the branch and build it. Run it if you have the hardware.
3. Check it against the list above.
4. Approve it, or request changes and say exactly what needs to change.

Try to review within a day, so branches do not pile up before a sprint review.

## Who reviews what

Ask the person who owns the area you changed. If you changed your own area, ask either teammate.

| Area                                      | Owner         |
| ----------------------------------------- | ------------- |
| Motion control and onboard path planning  | Minwoo Park   |
| Sensing, calibration and safety           | Aliya Abedeen |
| Web app, wireless, power and mechanics    | Kushal Garg   |

## If something goes wrong

- **You committed to `main` locally by mistake, and have not pushed.** First make sure everything is committed, because the reset discards uncommitted edits. Then move the commits to a branch: `git branch feature/my-change`, then `git reset --hard origin/main`, then `git checkout feature/my-change`.
- **You pushed to `main` by mistake.** Tell the team right away. Do not force-push to fix it.
- **Your branch is a mess.** Ask a teammate before you run `git reset --hard` or `git push --force`. Both can destroy work.
