"""Expose the configured academy version to Django templates."""

from django.conf import settings


def version(request):
    """Return the version under the SYS_VERSION key used in templates."""
    return {"SYS_VERSION": settings.VERSION}
