"""Serve the React entry page for both academy routes."""

from django.shortcuts import render
from django.views.decorators.cache import never_cache


@never_cache
def academy(request, proj_id=None):
    """Render the uncached React page for the catalog or a studio URL.

    Django accepts proj_id in the URL. The React router reads the project
    ID and loads its data in the browser.
    """
    return render(request, "react_frontend/index.html")
