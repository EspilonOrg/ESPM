/* SPDX-License-Identifier: MIT */
/*
 * ESPM - what the registry needs of the watchdog beyond its public API.
 *
 * Private to src/: espm_watchdog.h is vendored (the copies must not move for a call that no module and no integrator makes).
 */
#ifndef ESPM_WATCHDOG_PRIV_H
#define ESPM_WATCHDOG_PRIV_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Take and give the watchdog's own mutex, the one espm_watchdog_feed() takes.
 *
 * The registry deletes tasks of modules (a hung main task, a child that did not leave), and a task deleted while it holds a
 * FreeRTOS mutex never gives it back. A module task holds this one for the length of every watchdog_feed(), so the registry takes
 * it around each vTaskDelete: the victim is then either outside the section or waiting for the lock, and a task that waits for a
 * lock can be deleted without harm. On a single-core chip (C6, C3) that is true when vTaskDelete() returns. On a chip with two cores
 * (esp32, S3) the victim can still be running on the OTHER core at that point (the kernel only sends that core a yield request), and
 * could take this lock the moment it is given back: the registry keeps both locks until no core runs the victim
 * (delete_module_task_locked).
 *
 * Lock order, the only nesting that exists: the registry's mutex FIRST, this one second. Nothing takes the registry's mutex while
 * it holds this one (the checker releases it before it calls the registry), so the order cannot invert.
 *
 * No-ops when the watchdog never started (it has no mutex then).
 */
void espm_watchdog_hold(void);
void espm_watchdog_release(void);

/*
 * Push the deadline of a slot out for the length of a region of the registry: the module's main task is inside a call it must not be
 * killed in (a modem exchange of up to 127 s, an NVS write) and cannot feed the watchdog meanwhile. The checker skips the slot until `ms` have
 * passed; a watchdog_feed() (the registry feeds at the exit of the region) ends the extension at once, and a slot that is no longer active is
 * left alone. This is not espm_watchdog_hold(): that one locks the checker out for the length of a delete.
 *
 * Takes the watchdog's mutex: the registry calls it with its own held, the order that already exists (the registry's first).
 */
void espm_watchdog_extend(int handle, uint32_t ms);

/*
 * True from the instant the checker gives up on a slot (its module did not feed it in time) until the kill callback has returned: the grace
 * window in which the task has been notified and is about to be taken down. The registry shows it to should_exit(), so that a task that polls
 * it leaves by itself and runs its STOP in that window instead of being deleted at the end of it. The checker sets the mark before
 * it notifies the task, so a task woken by the notification already sees it. A plain read, no lock: the registry asks with its own held, on the
 * hot path of should_exit(), and a stale answer costs one more pass of a loop.
 */
bool espm_watchdog_expired(int handle);

#endif /* ESPM_WATCHDOG_PRIV_H */
