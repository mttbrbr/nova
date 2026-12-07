// Shared browser-journey helpers for the project picker and Studies navigation.
export const projectTrigger = (page) => page.locator('button[aria-haspopup="dialog"][data-project-id]');
export const currentProjectId = (page) => projectTrigger(page).getAttribute('data-project-id');

export async function openProject(page, id) {
  await projectTrigger(page).click();
  await page.getByRole('combobox', { name: 'Search projects and simulations', exact: true }).fill(id);
  await page.locator(`[role="option"][data-project-id="${id}"]:not([data-simulation-id])`).click();
}

export async function waitForProject(page, id) {
  await page.waitForFunction((value) => document.querySelector('button[aria-haspopup="dialog"][data-project-id]')?.dataset.projectId === value, id);
}

// The sweeps and the solver and design comparisons are the last section of the Rotor sheet (Studies had its own page).
export async function openStudies(page) {
  await page.getByRole('navigation', { name: 'Workspaces', exact: true }).getByRole('button', { name: 'Rotor', exact: true }).click();
  const section = page.getByRole('button', { name: 'Sweeps and comparisons', exact: true });
  if (await section.getAttribute('aria-expanded') !== 'true') await section.click();
}

export async function studyType(page, name) {
  await page.getByRole('navigation', { name: 'Study type', exact: true }).getByRole('button', { name: new RegExp(`^${name}`) }).click();
}

// "New project" asks for the project type first; the journeys keep the air propeller (the preselected type).
export async function confirmProjectType(page, type = null) {
  const dialog = page.getByRole('dialog', { name: 'What are you designing?' });
  await dialog.waitFor();
  if (type) await dialog.getByRole('button', { name: new RegExp(`^${type}`) }).click();
  await dialog.getByRole('button', { name: 'Create project', exact: true }).click();
  await dialog.waitFor({ state: 'detached' });
}

// The header's version button and its Versions panel (list of versions, name and actions).
export const versionButton = (page) => page.getByRole('button', { name: /^Version:/ });
export async function versionsPanel(page) {
  const panel = page.getByRole('dialog', { name: 'Versions' });
  if (!await panel.isVisible()) await versionButton(page).click();
  return panel;
}
export const currentVersionId = async (page) => (await versionButton(page).getAttribute('data-simulation-id')) || '';
export async function openVersion(page, id) {
  const panel = await versionsPanel(page);
  await panel.locator(`[data-simulation-id="${id}"]`).click();
}
export async function waitForVersion(page, id) {
  const panel = await versionsPanel(page);
  await panel.locator(`[data-simulation-id="${id}"]`).waitFor({ state: 'attached' });
  await page.keyboard.press('Escape');
}
