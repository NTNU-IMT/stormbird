// Code examples in several languages, where only one language is shown at a time, with buttons
// to switch between them.
//
// Usage in the markdown files: wrap the code blocks in a div with the class "code-tabs", with an
// empty line after the opening tag and before the closing tag, so that the code blocks are still
// rendered as markdown:
//
//     <div class="code-tabs">
//
//     ```python
//     ...
//     ```
//
//     ```rust
//     ...
//     ```
//
//     </div>
//
// The language of each tab is taken from the language of the code block. The chosen language is
// shared by all the code examples in the book, and is remembered between pages and visits.

(function () {
    "use strict";

    const storageKey = "stormbird-code-tabs-language";

    const languageNames = {
        python: "Python",
        rust: "Rust",
        c: "C",
        cpp: "C++",
        json: "JSON",
        bash: "Bash",
    };

    function languageOf(pre) {
        const code = pre.querySelector("code");

        if (code === null) {
            return null;
        }

        for (const className of code.classList) {
            if (className.startsWith("language-")) {
                return className.substring("language-".length);
            }
        }

        return null;
    }

    function storedLanguage() {
        try {
            return window.localStorage.getItem(storageKey);
        } catch (error) {
            return null;
        }
    }

    function storeLanguage(language) {
        try {
            window.localStorage.setItem(storageKey, language);
        } catch (error) {
            // Storage may be unavailable, e.g., in private browsing. The choice then only lasts
            // for the current page.
        }
    }

    const groups = [];

    function showLanguage(group, language) {
        const available = group.tabs.some((tab) => tab.language === language);
        const shown = available ? language : group.tabs[0].language;

        for (const tab of group.tabs) {
            const active = tab.language === shown;

            tab.button.classList.toggle("active", active);
            tab.button.setAttribute("aria-selected", active ? "true" : "false");
            tab.pre.hidden = !active;
        }
    }

    function selectLanguage(language) {
        storeLanguage(language);

        for (const group of groups) {
            showLanguage(group, language);
        }
    }

    function setUpGroup(container) {
        const blocks = Array.from(container.children).filter((child) => child.tagName === "PRE");

        const tabs = [];

        for (const pre of blocks) {
            const language = languageOf(pre);

            if (language !== null) {
                tabs.push({ language: language, pre: pre });
            }
        }

        if (tabs.length < 2) {
            return;
        }

        const bar = document.createElement("div");
        bar.className = "code-tabs-bar";
        bar.setAttribute("role", "tablist");

        for (const tab of tabs) {
            const button = document.createElement("button");
            button.type = "button";
            button.className = "code-tabs-button";
            button.setAttribute("role", "tab");
            button.textContent = languageNames[tab.language] || tab.language;
            button.addEventListener("click", () => selectLanguage(tab.language));

            tab.button = button;
            bar.appendChild(button);
        }

        container.insertBefore(bar, container.firstChild);

        const group = { tabs: tabs };
        groups.push(group);

        showLanguage(group, storedLanguage() || tabs[0].language);
    }

    function setUp() {
        for (const container of document.querySelectorAll(".code-tabs")) {
            setUpGroup(container);
        }
    }

    if (document.readyState === "loading") {
        document.addEventListener("DOMContentLoaded", setUp);
    } else {
        setUp();
    }
})();
