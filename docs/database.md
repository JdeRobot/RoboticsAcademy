### [Back to main README.][]

[Back to main README.]: ../README.md

# Database

Robotics Academy stores its exercises, worlds, robots and tools in a **PostgreSQL** database. It runs in its own container, separate from the Robotics Academy one, using the `jderobot/robotics-database` image.

- [How it works](#how-it-works)
- [Connecting to the database](#connecting-to-the-database)
- [Modifying the database](#modifying-the-database)
- [Tables](#tables)

## How it works

The database is created from three SQL files, loaded in this order:

| Order | File | Contents |
| --- | --- | --- |
| 1 | `RoboticsInfrastructure/database/worlds.sql` | Worlds, scenes, robots, tools and drivers |
| 2 | `database/exercises/db.sql` | Exercises and their links to worlds, tools and drivers |
| 3 | `database/django_auth.sql` | Tables used internally by Django, including the admin user |

`worlds.sql` belongs to the [RoboticsInfrastructure](https://github.com/JdeRobot/RoboticsInfrastructure) repository, which is included here as a git submodule. The other two files belong to this repository.

The image already includes a copy of the three files (see [Dockerfile.database](../scripts/RADI/Dockerfile.database)). The developer compose files (`compose_cfg/dev_*.yaml`) mount your local copies over them, so in development the database matches your checkout.

The files are only loaded when the container is created, and the compose files do not keep the data in a named volume. This means that:

- After editing a SQL file, or switching to a branch that changes one, you have to recreate the container.
- **Changes made in the running database are lost when the container is removed**, unless you save them to the SQL files first.

## Connecting to the database

| Setting | Value |
| --- | --- |
| Database | `academy_db` |
| User | `user-dev` |
| Password | `robotics-academy-dev` |
| Port | `5432` |
| Host | `127.0.0.1` from your machine, `my-postgres` from the Robotics Academy container |

These are development credentials. The Django side is configured in `DATABASES`, in [academy/settings.py](../academy/settings.py).

If the container does not start because port 5432 is in use, see [troubleshooting](troubleshooting.md).

## Modifying the database

### Using the Django Web Admin

1. Launch Robotics Academy in developer mode.
2. Open http://127.0.0.1:7164/admin/ and log in with user `user` and password `pass`.
3. Make your changes.
4. Go to the list page of the type you changed and click **Local Save**. This writes the database back to the SQL file:
   - From **Exercises**: `database/exercises/db.sql`
   - From any other type: `RoboticsInfrastructure/database/worlds.sql`
5. Check the result with `git diff` and commit it. Changes to `worlds.sql` have to be committed in the RoboticsInfrastructure repository.

**Local Save** shows no confirmation or error message, so always check the diff.

The fields of an exercise are explained in [Add the exercise to the database](InstructionsForDevelopers.md#add-the-exercise-to-the-database).

### Changing the structure

The tables are described by the models in [academy/models.py](../academy/models.py). If you add, remove or change a column, update both the model and the SQL file that creates the table.

## Tables

### Exercises

Defined in `database/exercises/db.sql`.

- `exercises`: the list of exercises.
  - `id`
  - `exercise_id`: unique text identifier, matches the exercise folder name
  - `name`
  - `description`
  - `tags`: list of tags, stored as text
  - `entrypoints`: list of additional entrypoints, stored as text
  - `status`: `ACTIVE`, `INACTIVE` or `PROTOTYPE`
  - `url`: exercise documentation
- `exercises_worlds`: worlds available in each exercise.
  - `id`
  - `exercise_id`
  - `world_id`
  - `is_default`: whether it is the default world of the exercise
- `exercises_tools`: tools used by each exercise.
  - `id`
  - `exercise_id`
  - `tool_id`: name of the tool
- `exercises_drivers`: drivers used by each exercise.
  - `id`
  - `exercise_id`
  - `driver_id`: name of the driver

In these three link tables, `exercise_id` is the numeric `exercises.id`, not the text `exercises.exercise_id`.

### Worlds

Defined in `RoboticsInfrastructure/database/worlds.sql`.

### Django

Defined in `database/django_auth.sql`. Django manages these tables and you should not need to edit them by hand.

- `auth_user`, `auth_group`, `auth_permission`: users, groups and permissions of the admin site.
- `auth_user_groups`, `auth_user_user_permissions`, `auth_group_permissions`: links between them.
- `django_admin_log`: history of changes made from the admin site.
- `django_content_type`: models known to Django.
- `django_migrations`: applied Django migrations.
- `django_session`: user sessions.
