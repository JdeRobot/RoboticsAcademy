"""
Serializers for Robotics Academy API.
"""

from rest_framework import serializers


class FileContentSerializer(serializers.Serializer):
    """Serialize text or base64-encoded bytes in the content field."""

    content = serializers.CharField()
