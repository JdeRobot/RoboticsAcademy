import type { Entry, ExtraApi } from "jderobot-ide-interface";

export interface EditorFileAdapterDeps {
  getFile: (project: string, fileName: string) => Promise<string>;
  saveFile: (
    project: string,
    fileName: string,
    content: string,
  ) => Promise<void>;
  onBinaryFile?: (file: Entry) => void;
}

export const getBinaryPreviewSkippedMessage = (fileName: string): string =>
  `Binary file "${fileName}" cannot be previewed as text in the editor.`;

export const createEditorFileAdapter = ({
  getFile,
  saveFile,
  onBinaryFile,
}: EditorFileAdapterDeps): ExtraApi["file"] => ({
  get: async (project: string, file: Entry) => {
    if (file.binary) {
      onBinaryFile?.(file);
      return "";
    }
    return getFile(project, file.path);
  },
  save: async (project: string, file: Entry, content: string) => {
    if (file.binary) {
      return;
    }
    return saveFile(project, file.path, content);
  },
});
