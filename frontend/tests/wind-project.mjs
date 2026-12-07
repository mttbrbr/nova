import assert from 'node:assert/strict';
import { chromium } from 'playwright';
import { confirmProjectType } from './helpers.mjs';

// A wind-turbine project: the rotor run in Rotor creates the version, then the site (System), the power curve and
// energy (Power) and the pitch control in reference winds, PI and LQR tuned by hand (Dynamics).
const browser = await chromium.launch({ executablePath: process.env.NOVA_CHROMIUM_PATH === 'managed' ? undefined : process.env.NOVA_CHROMIUM_PATH || '/usr/bin/chromium',
  headless: true, args: ['--no-sandbox', '--disable-dev-shm-usage'] });
try {
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
  const errors = [];
  page.on('pageerror', (error) => errors.push(error.message));
  const shot = (name) => (process.env.NOVA_DEBUG_DIR ? page.screenshot({ path: `${process.env.NOVA_DEBUG_DIR}/${name}.png` }) : null);
  await page.goto(process.env.NOVA_UI_TEST_URL || 'http://127.0.0.1:5174');
  const rail = page.getByRole('navigation', { name: 'Workspaces', exact: true });
  const control = page.getByRole('button', { name: 'New project', exact: true });
  if (!await control.isVisible()) await page.getByRole('button', { name: 'More actions', exact: true }).click();
  await control.click();
  await confirmProjectType(page, 'Wind turbine \\(horizontal');
  await rail.getByRole('button', { name: 'System', exact: true }).click();
  await page.getByRole('heading', { name: 'Run the rotor first', exact: true }).waitFor();

  await rail.getByRole('button', { name: 'Rotor', exact: true }).click();
  await page.getByRole('button', { name: 'Run simulation', exact: true }).click();
  await page.getByRole('dialog', { name: /^Run / }).getByRole('button', { name: 'Start run', exact: true }).click();
  await page.waitForTimeout(3000);

  await rail.getByRole('button', { name: 'System', exact: true }).click();
  await page.getByRole('button', { name: 'Compute site', exact: true }).click();
  await page.getByText('Mean wind at hub', { exact: true }).waitFor({ timeout: 60000 });
  await shot('wind-system');
  await rail.getByRole('button', { name: 'Power', exact: true }).click();
  await page.getByRole('button', { name: 'Compute power curve', exact: true }).click();
  await page.getByText('Annual energy', { exact: true }).waitFor({ timeout: 60000 });
  await page.getByRole('region', { name: 'Latest run' }).getByText('Energy', { exact: true }).waitFor();
  await page.locator('canvas').first().waitFor();
  await shot('wind-power');
  await page.getByRole('tab', { name: 'Energy', exact: true }).click();
  await page.getByText(/^Energy by wind speed/).first().waitFor();
  // leaving and coming back shows the saved run (and its time)
  await rail.getByRole('button', { name: 'System', exact: true }).click();
  await rail.getByRole('button', { name: 'Power', exact: true }).click();
  await page.getByText('Annual energy', { exact: true }).waitFor({ timeout: 15000 });
  await page.getByRole('button', { name: /^Operating strategy/ }).click();
  await page.getByLabel('Minimum rotor speed', { exact: true }).waitFor();
  await rail.getByRole('button', { name: 'Dynamics', exact: true }).click();
  await page.getByRole('button', { name: 'Simulate', exact: true }).click();
  await page.getByRole('table', { name: 'Results by reference wind' }).waitFor({ timeout: 120000 });
  await page.getByText('Pitch PI loop', { exact: true }).waitFor();
  await shot('wind-dynamics');
  // gains by hand: the ticked winds run again and the previous response stays dashed
  await page.getByRole('button', { name: 'Manual gains', exact: true }).click();
  const kp = page.getByRole('textbox', { name: 'K_P', exact: true });
  await kp.waitFor();
  await kp.fill(String(Number((Number(await kp.inputValue()) * 1.5).toPrecision(4))));
  await kp.blur();
  await page.getByText('before the last edit', { exact: true }).first().waitFor({ timeout: 120000 });
  await page.getByText(/^Preview with the inputs on screen/).waitFor();
  // yaw: the IEC extreme direction change turns the wind, the PI yaw control follows it with the nacelle
  await page.getByRole('button', { name: /^Yaw control/ }).click();
  await page.getByRole('group', { name: 'Yaw strategy', exact: true }).getByRole('button', { name: 'PI', exact: true }).click();
  await page.getByLabel('Yaw K_P', { exact: true }).waitFor();
  await page.getByRole('button', { name: /^Reference winds/ }).click();
  const edc = page.getByRole('checkbox', { name: 'Simulate IEC extreme direction change (EDC)', exact: true });
  await edc.check();
  await page.getByRole('columnheader', { name: /^Yaw error max/ }).waitFor({ timeout: 120000 });
  await page.getByRole('table', { name: 'Results by reference wind' }).getByRole('button', { name: /^EDC / }).click();
  await page.getByText(/^Wind direction and nacelle yaw/).first().waitFor();
  await page.getByText('normal to the rotor', { exact: true }).first().waitFor();
  await shot('wind-dynamics-yaw');
  await edc.uncheck();
  await page.getByRole('columnheader', { name: /^Yaw error max/ }).waitFor({ state: 'detached', timeout: 120000 });
  // LQR, its gain schedule and the matrices entry by entry
  await page.getByRole('button', { name: /^Controller/ }).first().click();
  await page.getByRole('button', { name: 'LQR', exact: true }).click();
  await page.getByRole('table', { name: 'LQR gain schedule' }).waitFor({ timeout: 120000 });
  await page.getByRole('button', { name: /^Advanced · Q, R and K/ }).click();
  const q = page.getByRole('textbox', { name: 'Q Ω Ω', exact: true });
  await q.waitFor({ timeout: 30000 });
  await q.fill(String(Number((Number(await q.inputValue()) * 4).toPrecision(4))));
  await q.blur();
  await page.getByText('given by hand', { exact: true }).first().waitFor({ timeout: 30000 });
  await page.getByText('baseline PI', { exact: true }).first().waitFor({ timeout: 120000 });
  await shot('wind-dynamics-lqr');
  await rail.getByRole('button', { name: 'Acoustics', exact: true }).click();
  await page.getByRole('button', { name: 'Compute noise', exact: true }).click();
  await page.getByText('Apparent sound power', { exact: true }).waitFor({ timeout: 60000 });
  await page.getByText(/^Spectrum at /).first().waitFor();
  await shot('wind-acoustics');
  await page.getByRole('button', { name: 'Optimise', exact: true }).click();
  await page.getByText('Design optimiser', { exact: true }).first().waitFor({ timeout: 30000 }).catch(() => page.locator('.react-flow__node').first().waitFor());
  assert.deepEqual(errors, []);
  console.log('wind project journey passed');
} finally {
  await browser.close();
}
