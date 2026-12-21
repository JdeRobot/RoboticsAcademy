"""Configure the Django app that owns the exercise and world models."""

from django.apps import AppConfig


class AcademyConfig(AppConfig):
    """Use BigAutoField for models without an explicit primary key."""

    default_auto_field = "django.db.models.BigAutoField"
    name = "academy"
