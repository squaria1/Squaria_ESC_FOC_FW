const vscode = require("vscode");

const TASK_NAME = "ST-Link: SWO printf";

function activate(context) {
  context.subscriptions.push(
    vscode.commands.registerCommand("squaria.swoPrintf", async () => {
      const tasks = await vscode.tasks.fetchTasks();
      const task = tasks.find((item) => item.name === TASK_NAME);
      if (!task) {
        vscode.window.showErrorMessage(
          "ST-Link: SWO printf task was not found. Open the PlatformIO project folder."
        );
        return;
      }
      await vscode.tasks.executeTask(task);
    })
  );
}

function deactivate() {}

module.exports = { activate, deactivate };
