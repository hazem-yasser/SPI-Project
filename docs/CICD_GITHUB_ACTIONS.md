# CI/CD with GitHub Actions & YAML — Explained Simply

If you've heard terms like **CI/CD**, **GitHub Actions**, and **YAML (`.yml`)**, this guide explains what they mean and how they are applied to this SPI Verilog & FPGA project.

---

## 1. What Is CI/CD?

Think of **CI/CD** as an **automatic robot lab assistant** that runs on GitHub's servers every time you or your friends push code:

- **CI (Continuous Integration):**
  Every time someone runs `git push` or opens a Pull Request (PR), GitHub automatically spins up a fresh cloud Linux computer, downloads your repo, compiles all Verilog files, runs every testbench (`iverilog` + `vvp`), and checks synthesis/latches (`yosys`).
  - If all tests pass → you get a **green checkmark (✅)** on GitHub.
  - If someone accidentally breaks a module or introduces a latch → you get a **red X (❌)** immediately, before broken code gets merged.

- **CD (Continuous Delivery / Deployment):**
  After CI passes, CD can automatically package outputs (e.g., simulation logs, documentation, or build artifacts) so teammates can download verified results directly from GitHub. *(Note: Intel Quartus Prime Lite is free to use with no paid license, though it is closed-source proprietary software and ~10+ GB in size, so our `Makefile` and GitHub Actions CI intentionally ignore proprietary tools and run strictly **100% open-source tools** — Icarus Verilog + Yosys — which install in seconds on free cloud runners!)*

---

## 2. What Is a YAML (`.yml`) File?

**YAML** stands for *"YAML Ain't Markup Language"*. It is a human-readable configuration format that uses **indentation (spaces, never tabs!)** and `key: value` pairs — similar to Python indentation.

In GitHub Actions, your automation recipe lives inside:
```text
.github/workflows/ci.yml
```
GitHub automatically scans `.github/workflows/` for `.yml` files and runs them whenever the configured triggers happen.

---

## 3. Anatomy of Our Workflow ([`ci.yml`](../.github/workflows/ci.yml))

Here is what every section in `.github/workflows/ci.yml` means:

| YAML Key | What It Means | In Our Project |
|---|---|---|
| `name:` | Friendly label shown in the GitHub **Actions** tab | `SPI Project CI` |
| `on:` | **Triggers** — *when* should this workflow run? | On every `push` to `main`/`master` and every `pull_request` |
| `jobs:` | Group of independent tasks to run | We define a `verify` job |
| `runs-on:` | What cloud OS machine GitHub gives you for free | `ubuntu-latest` (fresh Ubuntu VM) |
| `steps:` | Ordered list of commands inside that job | 1. Checkout code<br>2. Install `iverilog`, `yosys` & `verilator`<br>3. Run `make sim`<br>4. Run `make synth`<br>5. Upload logs as artifacts |
| `uses:` | Reuses a pre-built community action | `actions/checkout@v7` clones your repo onto the runner |
| `run:` | Runs a normal terminal command | `make sim`, `make synth` |

---

## 4. Step-by-Step: What Happens When You `git push`

1. You edit RTL (for example, `spi_fpga/rtl/spi_master_fsm.v`) and run `git push`.
2. GitHub sees the push matches `on: push:` in `.github/workflows/ci.yml`.
3. GitHub starts a clean `ubuntu-latest` runner.
4. The runner checks out your repository (`actions/checkout@v7`).
5. It installs **Icarus Verilog** (`iverilog`), **Yosys** (`yosys`) and **Verilator** (`verilator`) from a pinned release of the OSS CAD Suite.
6. It runs **`make sim`** (runs the generic SPI IP regression, `spi_generic` in all 4 SPI modes, the `spi_fpga` 30-check suite, the `spi_trim_loader` full suite, and the random-seed boot test).
7. It runs **`make synth`** (runs Verilator lint on `spi_generic`, then Yosys synthesis, and asserts **zero unintended latches** in both FPGA tops).
8. If everything passes, GitHub shows a ✅ badge next to your commit and uploads `sim/*.log` so anyone on your team can inspect the test report!

---

## 5. Why Using a `Makefile` Makes CI/CD Clean

Instead of duplicating long `iverilog ...` commands inside `.github/workflows/ci.yml`, both **you (locally)** and **GitHub Actions (in the cloud)** call the exact same commands:

```bash
make sim     # Run all simulations
make synth   # Run Yosys synthesis & latch check
```

If `make all` passes on your laptop, you can be confident it will pass in GitHub Actions too.

---

## 6. How to View It on GitHub

1. Push your repo to GitHub (including `.github/workflows/ci.yml`).
2. Open your repository page on GitHub in a browser.
3. Click the **Actions** tab at the top.
4. Click the latest workflow run → click **verify** to watch live terminal logs of every step!
