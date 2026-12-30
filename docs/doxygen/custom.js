// The API reference is light or dark as the guides: both keep the choice of the user in the "mode" of the browser
Object.defineProperty(DoxygenAwesomeDarkModeToggle, "userPreference", {
    get() {
        const mode = localStorage.getItem("mode");
        return mode === "dark" || (mode !== "light" && this.systemPreference);
    },
    set(dark) {
        localStorage.setItem("mode", dark ? "dark" : "light");
        localStorage.setItem("theme", dark ? "dark" : "light");
        this.enableDarkMode(dark);
    }
});
DoxygenAwesomeDarkModeToggle.onSystemPreferenceChanged();
DoxygenAwesomeDarkModeToggle.init();
DoxygenAwesomeFragmentCopyButton.init();
DoxygenAwesomeParagraphLink.init();
