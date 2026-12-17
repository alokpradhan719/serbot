
/*
  SafePath Week 2 Progress Tracker

  Independent of:
  - ESP32 communication
  - Robot movement
  - Mapping
  - Mission controls
  - Telemetry
*/

(function () {
  'use strict';

  const STORAGE_KEY = 'safepath.week2.day2.acceptancePassed';

  const checkbox = document.getElementById('day2Passed');
  const doneCount = document.getElementById('week2DoneCount');
  const percent = document.getElementById('week2Percent');
  const progressBar = document.getElementById('week2ProgressBar');
  const status = document.getElementById('day2Status');
  const day2Card = document.getElementById('week2Day2');

  if (!checkbox || !doneCount || !percent || !progressBar || !status) {
    console.warn('[SafePath] Week 2 tracker elements not found.');
    return;
  }

  function renderProgress() {
    const day2Complete = checkbox.checked;

    // Day 1 is already verified.
    const completedDays = day2Complete ? 2 : 1;

    const progress = Math.round((completedDays / 5) * 100);

    doneCount.textContent = completedDays + ' / 5';
    percent.textContent = progress + '%';
    progressBar.style.width = progress + '%';

    status.textContent = day2Complete
      ? 'COMPLETED'
      : 'IN PROGRESS';

    status.style.color = day2Complete
      ? 'var(--ok)'
      : 'var(--warn)';

    if (day2Card) {
      day2Card.classList.toggle('day-done', day2Complete);
      day2Card.classList.toggle('day-active', !day2Complete);
    }
  }

  // Restore saved Day 2 status.
  try {
    checkbox.checked = localStorage.getItem(STORAGE_KEY) === 'true';
  } catch (error) {
    checkbox.checked = false;
    console.warn('[SafePath] Could not load saved progress.', error);
  }

  checkbox.addEventListener('change', function () {
    if (checkbox.checked) {
      const confirmed = window.confirm(
        'Have all Day 2 acceptance tests passed successfully?'
      );

      if (!confirmed) {
        checkbox.checked = false;
      }
    }

    try {
      localStorage.setItem(
        STORAGE_KEY,
        checkbox.checked ? 'true' : 'false'
      );
    } catch (error) {
      console.warn('[SafePath] Could not save progress.', error);
    }

    renderProgress();
  });

  renderProgress();

  console.log('[SafePath] Week 2 progress tracker initialized.');
})();
