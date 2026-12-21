"""Register the admin pages that export exercise and world data."""

from django.contrib import admin
from .models import Exercise, Scene, World, Tool, Robot, SceneSupportedTools

# Register your models here.


class SaveExAdmin(admin.ModelAdmin):
    """Show the Local Save action for exercise records."""

    change_list_template = "./admin/change_list_ex.html"


class SaveWorldAdmin(admin.ModelAdmin):
    """Use the world export action on pages that edit the world configuration."""

    change_list_template = "./admin/change_list_world.html"


admin.site.register(Exercise, SaveExAdmin)
admin.site.register(Tool, SaveWorldAdmin)
admin.site.register(World, SaveWorldAdmin)
admin.site.register(Scene, SaveWorldAdmin)
admin.site.register(Robot, SaveWorldAdmin)
admin.site.register(SceneSupportedTools, SaveWorldAdmin)
