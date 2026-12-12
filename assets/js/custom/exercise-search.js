
document.addEventListener("DOMContentLoaded", function () {
  const searchInput = document.getElementById("exerciseSearch");
  const searchResults = document.getElementById(
    "exerciseSearchResults"
  );
  const noResults = document.getElementById("exerciseNoResults");

  if (!searchInput) return;

  const exerciseCards = Array.from(
    document.querySelectorAll(".exercise-card")
  );

  function filterExercises() {
    const query = searchInput.value.trim().toLowerCase();

    let visibleCount = 0;

    exerciseCards.forEach(function (card) {
      const searchableText =
        card.getAttribute("data-search") || "";

      const matches = searchableText.includes(query);

      card.style.display = matches ? "flex" : "none";

      if (matches) {
        visibleCount++;
      }
    });

    if (searchResults) {
      searchResults.textContent = query
        ? `Showing ${visibleCount} of ${exerciseCards.length} exercises`
        : `${exerciseCards.length} exercises available`;
    }

    if (noResults) {
      noResults.style.display =
        visibleCount === 0 ? "block" : "none";
    }
  }

  searchInput.addEventListener("input", filterExercises);

  filterExercises();
});
