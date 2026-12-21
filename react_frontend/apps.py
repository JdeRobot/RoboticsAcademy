"""Register the React frontend with Django."""

from django.apps import AppConfig


class ReactFrontendConfig(AppConfig):
    """Identify the app that supplies the shared React page template."""

    name = "react_frontend"
