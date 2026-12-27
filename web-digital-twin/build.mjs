import fs from "node:fs";
import path from "node:path";
import { buildBaseStyles } from "./app_ui.js";

const rootDir = path.dirname(new URL(import.meta.url).pathname);
const engineSrc = fs.readFileSync(path.join(rootDir, "engine.js"), "utf8");
const uiSrc = fs.readFileSync(path.join(rootDir, "app_ui.js"), "utf8");

function stripExports(code) {
  return code
    .replace(/^\s*import\s+\{[\s\S]*?\}\s+from\s+["']\.\/engine\.js["'];?\s*$/gm, "")
    .replace(/^\s*export\s+(?=(?:const|let|var|function|class)\b)/gm, "");
}

const bundledJs = `(() => {\n"use strict";\n${stripExports(engineSrc)}\n\n${stripExports(uiSrc)}\n`;

function makeHtml({ artifactMode }) {
  const styles = buildBaseStyles({ artifactMode });
  const headExtra = artifactMode
    ? `<script src="https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js"></script>`
    : "";
  const bodyClass = artifactMode
    ? ` class="bg-[var(--background)] text-[var(--foreground)] antialiased p-0 m-0"`
    : "";
  const mountCall = `mountDigitalTwin(document.getElementById("app"), { includeThemeToggle: ${artifactMode ? "false" : "true"} });\n})();`;

  return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>26NUEDC-H 车载平衡滚球数字孪生实验室</title>
  <meta name="description" content="2026 全国大学生电子设计竞赛 H 题《车载平衡滚球运动控制系统》省一等奖作品 1:1 实时物理数字孪生、TASK3 双段开环自标定与 50Hz 惯性前馈可视化调参台。">
  <link rel="icon" type="image/svg+xml" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'%3E%3Crect width='32' height='32' rx='8' fill='%230b67b2'/%3E%3Ctext x='16' y='22' text-anchor='middle' font-family='system-ui,sans-serif' font-size='18' font-weight='800' fill='white'%3EH%3C/text%3E%3C/svg%3E">
  ${headExtra}
  <style>
${styles}
  </style>
</head>
<body${bodyClass}>
  <div id="app"${artifactMode ? "" : " data-pagefind-ignore"}></div>
  <script>
${bundledJs}
${mountCall}
  </script>
</body>
</html>
`;
}

fs.mkdirSync(path.join(rootDir, "dist"), { recursive: true });
const standaloneHtml = makeHtml({ artifactMode: false });
const artifactHtml = makeHtml({ artifactMode: true });

fs.writeFileSync(path.join(rootDir, "index.html"), standaloneHtml, "utf8");
fs.writeFileSync(path.join(rootDir, "dist", "artifact_preview.html"), artifactHtml, "utf8");

console.log(`Built index.html (${(standaloneHtml.length / 1024).toFixed(1)} KB)`);
console.log(`Built dist/artifact_preview.html (${(artifactHtml.length / 1024).toFixed(1)} KB)`);
