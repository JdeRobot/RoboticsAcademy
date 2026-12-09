### [Back to main README.][]

[Back to main README.]: ../README.md

# Database

Robotics Academy uses a **PostgreSQL** database (`django.db.backends.postgresql`) configured in [`academy/settings.py`](../academy/settings.py):

- **Database name:** `academy_db`
- **User:** `user-dev`
- **Host / Port:** `my-postgres:5432`

The schema is managed via Django ORM migrations from [`academy/models.py`](../academy/models.py) alongside Django's built-in auth, admin, content-type, migration, and session tables.

### Application Tables

Defined in [`academy/models.py`](../academy/models.py):

- **`tools`**: Tools available in the platform.
  - `name` (primary key), `base_config`
- **`robots`**: Robot definitions and launch configurations.
  - `id`, `name`, `launch_file_path`, `entity`, `extra_config`, `model_path`
- **`scenes`**: Simulation environments.
  - `id`, `name`, `launch_file_path`, `tools_config`, `ros_version`, `type`, `model_path`
- **`worlds`**: Combines a scene (`scene_id` → `scenes`) with one or more robots (`worlds_robots`).
  - `id`, `name`, `scene_id`
- **`exercises`**: Robotics Academy exercises.
  - `id`, `exercise_id`, `name`, `description`, `tags`, `entrypoints`, `status`, `url`
- **`exercises_worlds`**: Join table linking `exercises` and `worlds`.
  - `id`, `exercise_id`, `world_id`, `is_default`
- **`exercises_tools`**: Many-to-many join table linking `exercises` and `tools`.
  - `id`, `exercise_id`, `tool_id`
- **`worlds_robots`**: Join table linking `worlds` and `robots` with starting poses.
  - `id`, `world_id`, `robot_id`, `poses`

### Django System Tables

Created and managed automatically by Django migrations:

- `auth_group` (`id`, `name`)
- `auth_group_permissions` (`id`, `group_id`, `permission_id`)
- `auth_permission` (`id`, `content_type_id`, `codename`, `name`)
- `auth_user` (`id`, `password`, `last_login`, `is_superuser`, `username`, `last_name`, `email`, `is_staff`, `is_active`, `date_joined`, `first_name`)
- `auth_user_groups` (`id`, `user_id`, `group_id`)
- `auth_user_user_permissions` (`id`, `user_id`, `permission_id`)
- `django_admin_log` (`id`, `action_time`, `object_id`, `object_repr`, `change_message`, `content_type_id`, `user_id`, `action_flag`)
- `django_content_type` (`id`, `app_label`, `model`)
- `django_migrations` (`id`, `app`, `name`, `applied`)
- `django_session` (`session_key`, `session_data`, `expire_date`)
