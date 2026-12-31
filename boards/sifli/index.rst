.. _boards-sifli:

SiFli Technologies
##################

.. toctree::
   :maxdepth: 1
   :glob:

   **/*

SiFli validation
****************

From the Zephyr repository root in an initialized west workspace with the
Zephyr SDK Arm toolchain, run the same build selection as the PR check:

.. code-block:: shell

   west update cmsis_6 hal_sifli
   python scripts/ci/sifli/build.py

The check compares the SiFli boards reported by west with the board definitions.
Each board must build Hello World, kernel.common and drivers.entropy. Inspect
``build-ci/<board>/<scenario>/twister.json`` for the result. A filtered or
missing scenario fails the check.

For upstream submissions, run **Zephyr upstream preflight** from
``downstream/main`` with two full downstream commit IDs. The range excludes
``start`` and includes ``end``. The workflow replays a linear series on the
reported upstream main commit and runs compliance and Twister there.

LCD hardware tests
==================

**SiFli hardware validation** uses a private Linux runner with label and
runner group ``sifli-lab``. Restrict the group to this repository and the
``sifli_hil.yml`` workflow at ``refs/heads/downstream/main``. Protect that
branch with trusted reviews for all changes, including workflow and lab
scripts. Block bypasses and force pushes before granting runner access.

Configure the ``sifli-lab`` environment for the protected branch. Set its
``SIFLI_LAB_URL`` to a protocol 4 SDK Lab Agent endpoint reachable from the
runner. The Transit Scheduler uses a different allocation API. Install
Python 3.12 with PyYAML in ``$HOME/v312`` for the runner service account.
Set the repository variable ``SIFLI_HIL_ENABLED`` to ``true`` for pushes
and manual runs on the protected branch.

For pre-merge tests, first configure a separate ``sifli-lab-pr`` environment
with the same branch restriction and agent URL, required trusted reviewers
and self-approval disabled. Then set ``SIFLI_HIL_PR_ENABLED`` to ``true``.
After **SiFli LCD firmware** succeeds on the PR, dispatch the hardware
workflow on ``downstream/main`` with the PR number and its full head SHA.
Review the firmware source and run ID before approving the deployment.

The hosted builder runs ``python scripts/ci/sifli/build.py --hil-sha <sha>``.
The lab runner uses the default branch adapter and a pinned SDK client. It
checks the partition table, application addresses, vectors and boot banner
before reserving each board. The node manages reset and the 1 Mbaud UART.

* ``sf32lb52_devkit_lcd`` uses ``sf32lb52-lcd_n16r8``.
* ``sf32lb57_devkit_lcd_n16r16`` uses ``sf32lb57-lcd_n16r16_qspi``.

The hardware artifact contains JUnit reports and device, flash and serial
logs. Check ``device.log`` for the holder and testbed if release fails.
Verify ownership with the lab operator before clearing a reservation.
