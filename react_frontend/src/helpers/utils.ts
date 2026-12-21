import { getFile, getHelperFile } from "Api";
import { Entry } from "jderobot-ide-interface";
import JSZip from "jszip";
import { RefObject } from "react";

/** Download the source as a .cpp file for cpp or a .py file otherwise. */
export const saveCode = (
  fileName: string,
  python_code: string,
  language?: string,
) => {
  let extension = ".py";
  if (language === "cpp") {
    extension = ".cpp";
  }
  const blob = new Blob([python_code], { type: "text/plain; charset=utf-8" });
  const a = document.createElement("a"),
    url = URL.createObjectURL(blob);
  a.href = url;
  a.download = fileName + extension;
  document.body.appendChild(a);
  a.click();
  setTimeout(function () {
    document.body.removeChild(a);
    window.URL.revokeObjectURL(url);
  }, 0);
};

/** Listen for an event on document until the same listener is removed. */
export function subscribe(eventName: string, listener: (e: unknown) => void) {
  document.addEventListener(eventName, listener);
}

/** Remove the listener passed to subscribe for this event name. */
export function unsubscribe(eventName: string, listener: (e: unknown) => void) {
  document.removeEventListener(eventName, listener);
}

/** Dispatch a document event with the supplied value in event.detail. */
export function publish(eventName: string, extra?: unknown) {
  const event = new CustomEvent(eventName, { detail: extra });
  document.dispatchEvent(event);
}

/**
 * Add the language template tree to the run archive, preserving folders and
 * adapting C++ helpers to the selected entry point.
 */
export const zipHelperFiles = async (
  zip: JSZip,
  files: Entry[],
  project: string,
  language: string,
  entrypoint: Entry,
) => {
  for (const file of files) {
    if (file.is_dir) {
      await zipHelperFolder(zip, file, project, language, entrypoint);
    } else {
      await zipHelperFile(
        zip,
        file.path,
        file.name,
        project,
        language,
        entrypoint,
      );
    }
  }
};

/**
 * Copy a helper into the archive. In C++ text files, replace the first
 * academy.cpp reference with the entry point path.
 */
const zipHelperFile = async (
  zip: JSZip,
  file_path: string,
  file_name: string,
  project: string,
  language: string,
  entrypoint: Entry,
  binary?: boolean,
) => {
  let content = await getHelperFile(project, language, file_path, binary);

  if (binary) {
    zip.file(file_name, content, { binary: binary });
    return;
  }

  if (language === "cpp") {
    content = content.replace("academy.cpp", `${entrypoint.path}`);
  }

  zip.file(file_name, content);
};

/** Copy a helper directory recursively, using the binary flag on each file. */
const zipHelperFolder = async (
  zip: JSZip,
  file: Entry,
  project: string,
  language: string,
  entrypoint: Entry,
) => {
  const folder = zip.folder(file.name);

  if (folder === null) {
    return;
  }

  for (let index = 0; index < file.files.length; index++) {
    const element = file.files[index];
    if (element.is_dir) {
      await zipHelperFolder(folder, element, project, language, entrypoint);
    } else {
      await zipHelperFile(
        folder,
        element.path,
        element.name,
        project,
        language,
        entrypoint,
        element.binary,
      );
    }
  }
};

/**
 * Fetch project files into the supplied archive, preserving the directory tree
 * and binary content.
 */
export const zipCodeFiles = async (
  zip: JSZip,
  files: Entry[],
  project: string,
  user?: string,
) => {
  for (const file of files) {
    if (file.is_dir) {
      await zipCodeFolder(zip, file, project, user);
    } else {
      await zipCodeFile(zip, file, project, user);
    }
  }
};

/** Fetch a project file by path and store it by name in the current folder. */
const zipCodeFile = async (
  zip: JSZip,
  file: Entry,
  project: string,
  user?: string,
) => {
  const content = await getFile(project, file.path, user, file.binary);
  zip.file(file.name, content, { binary: file.binary });
};

/** Recreate a project directory and its children in the archive. */
const zipCodeFolder = async (
  zip: JSZip,
  file: Entry,
  project: string,
  user?: string,
) => {
  const folder = zip.folder(file.name);

  if (folder === null) {
    return;
  }

  for (let index = 0; index < file.files.length; index++) {
    const element = file.files[index];
    if (element.is_dir) {
      await zipCodeFolder(folder, element, project, user);
    } else {
      await zipCodeFile(folder, element, project, user);
    }
  }
};

/** Cancel pending browser timers using their React refs. */
export const clearTimeouts = (timeoutsRef: RefObject<number | null>[]) => {
  for (const element of timeoutsRef) {
    if (element.current) {
      window.clearTimeout(element.current);
    }
  }
};
