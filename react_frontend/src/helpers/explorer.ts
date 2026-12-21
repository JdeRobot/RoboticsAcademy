import {
  createFile,
  createFolder,
  deleteFile,
  deleteFolder,
  getFile,
  getFileList,
  renameFile,
  renameFolder,
  uploadFile,
} from "Api";
import { CreateFile, type newTemplate } from "Components/fileCreator";

/**
 * Connect the Code explorer to the project API. The new file dialog passes its
 * template choice and the helper conflict warning to createFile.
 */
export const fileExplorer = (warning: (msg: string) => void) => {
  return {
    name: "Code",
    list: (project: string, user?: string) => {
      return getFileList(project, user);
    },
    file: {
      create: (
        project: string,
        location: string,
        name: string,
        user?: string,
      ) => {
        return createFile(project, name, location, user);
      },
      get: (project: string, path: string, user?: string) => {
        return getFile(project, path, user);
      },
      rename: (
        project: string,
        oldPath: string,
        newPath: string,
        user?: string,
      ) => {
        return renameFile(project, oldPath, newPath, user);
      },
      delete: (project: string, path: string, user?: string) => {
        return deleteFile(project, path, user);
      },
      upload: (
        project: string,
        path: string,
        name: string,
        content: string,
        user?: string,
      ) => {
        return uploadFile(project, name, path, content, user);
      },
    },
    folder: {
      create: (
        project: string,
        location: string,
        name: string,
        user?: string,
      ) => {
        return createFolder(project, name, location, user);
      },
      rename: (
        project: string,
        oldPath: string,
        newPath: string,
        user?: string,
      ) => {
        return renameFolder(project, oldPath, newPath, user);
      },
      delete: (project: string, path: string, user?: string) => {
        return deleteFolder(project, path, user);
      },
    },
    modals: {
      createFile: {
        component: CreateFile,
        onCreate: (
          project: string,
          location: string,
          user?: string,
          data?: newTemplate,
        ) => {
          if (data === undefined) {
            return;
          }
          return createFile(
            project,
            data.fileName,
            location,
            data.templateType,
            warning,
            user,
          );
        },
      },
    },
  };
};
