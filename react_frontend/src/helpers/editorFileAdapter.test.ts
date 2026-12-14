import assert from "node:assert/strict";
import test from "node:test";
import type { Entry } from "jderobot-ide-interface";

import {
  createEditorFileAdapter,
  getBinaryPreviewSkippedMessage,
} from "./editorFileAdapter";

const makeEntry = (overrides: Partial<Entry>): Entry => ({
  name: "academy.py",
  is_dir: false,
  path: "academy.py",
  group: "code",
  access: true,
  binary: false,
  files: [],
  ...overrides,
});

test("skips text fetch and save for binary uploads such as .onnx models", async () => {
  const calls: string[] = [];
  const notifications: string[] = [];
  const onnxEntry = makeEntry({
    name: "mobilenet.onnx",
    path: "mobilenet.onnx",
    binary: true,
  });

  const adapter = createEditorFileAdapter({
    getFile: async (project, path) => {
      calls.push(`get:${project}:${path}`);
      return "unexpected";
    },
    saveFile: async (project, path, content) => {
      calls.push(`save:${project}:${path}:${content}`);
    },
    onBinaryFile: (file) => {
      notifications.push(getBinaryPreviewSkippedMessage(file.name));
    },
  });

  const content = await adapter.get("object_detection", onnxEntry);
  await adapter.save("object_detection", onnxEntry, content);

  assert.equal(content, "");
  assert.deepEqual(calls, []);
  assert.deepEqual(notifications, [
    'Binary file "mobilenet.onnx" cannot be previewed as text in the editor.',
  ]);
});

test("preserves text fetch and save for non-binary files", async () => {
  const saved: Array<[string, string, string]> = [];
  const notifications: string[] = [];
  const pyEntry = makeEntry({
    name: "academy.py",
    path: "academy.py",
    binary: false,
  });

  const adapter = createEditorFileAdapter({
    getFile: async () => "print('hello')",
    saveFile: async (project, path, content) => {
      saved.push([project, path, content]);
    },
    onBinaryFile: (file) => {
      notifications.push(file.name);
    },
  });

  const content = await adapter.get("object_detection", pyEntry);
  await adapter.save("object_detection", pyEntry, "print('updated')");

  assert.equal(content, "print('hello')");
  assert.deepEqual(saved, [
    ["object_detection", "academy.py", "print('updated')"],
  ]);
  assert.deepEqual(notifications, []);
});
