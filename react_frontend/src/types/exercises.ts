/** Catalog entry with tags encoded as a string for the exercise card. */
export interface Exercise {
  exercise_id: string;
  name: string;
  description: string;
  tags: string;
  status: ExerciseStatus;
}

/** Studio data with parsed tags and entry points. Worlds load separately. */
export interface ExerciseData {
  name: string;
  exercise_id: string;
  url: string;
  tools: string[];
  tags: string[];
  worlds: object[];
  entrypoints: string[];
}

/** Lifecycle state used to style the catalog card. */
export type ExerciseStatus = "ACTIVE" | "INACTIVE" | "PROTOTYPE";
/** Catalog fields available for case-insensitive search. */
export type Filters = "name" | "tags" | "description" | "status";
