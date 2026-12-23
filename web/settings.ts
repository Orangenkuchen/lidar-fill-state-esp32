/**
 * Information of a wifi connction
 */
interface WifiInfo
{
    /**
     * The name of the wifi
     */
    ssid: string,

    /**
     * The mac address of the wifi
     */
    bssid: Array<number>,

    /**
     * The signal strength in decibell
     */
    signal_strength: number,

    /**
     * The channel of the wifi
     */
    channel: number,
    secondary_channel: string,

    /**
     * Then authentication method of the wifi
     */
    auth_method: string
}

let wifiIconText: Promise<string> | null = null;

class SvgIcon extends HTMLElement {
  async connectedCallback() {
    if (wifiIconText == null) {
        wifiIconText = new Promise(
            async (success) => {
                const src = this.getAttribute("src");

                if (src == null) {
                    return;
                }

                const response = await fetch(src);
                success(await response.text());
            }
        );
    }

    this.innerHTML = await wifiIconText;
  }
}

/**
 * The Class for the settings.
 */
class Main
{
    // #region fields
    private readonly uploadForm: HTMLFormElement;
    private readonly selectElement: HTMLSelectElement;
    private readonly fileInput: HTMLInputElement;
    private readonly progress: HTMLProgressElement;
    private readonly submitButton: HTMLButtonElement;
    private readonly status: HTMLParagraphElement;
    private readonly wifiContainer: HTMLDivElement;
    private readonly wifiInfoTemplate: HTMLTemplateElement;
    private readonly wifiInterval: number;
    // #endregion

    // #region ctor
    /**
     * Initializes the class
     */
    public constructor()
    {
        this.uploadForm = <HTMLFormElement>document.getElementById("model-upload");
        if (this.uploadForm == null)
        {
            throw new Error("The upload form with the id \"model-upload\" wasn't found.");
        }
        this.selectElement = <HTMLSelectElement>document.querySelector("form.Settings select");
        if (this.selectElement == null)
        {
            throw new Error("The select element for the wifiname wasn't found in the settings form.");
        }

        this.fileInput = <HTMLInputElement>document.getElementById("model-file");
        if (this.fileInput == null)
        {
            throw new Error("The model-input with the id \"model-file\" wan't found.");
        }

        this.progress = <HTMLProgressElement>document.getElementById("model-upload-progress");
        if (this.progress == null)
        {
            throw new Error("The progess element with the id \"model-upload-progress\" wan't found.");
        }

        this.submitButton = <HTMLButtonElement>document.getElementById("model-upload-submit");
        if (this.submitButton == null)
        {
            throw new Error("The submit button with the id \"model-upload-submit\" wan't found.");
        }

        this.status = <HTMLParagraphElement>document.getElementById("status");
        if (this.status == null)
        {
            throw new Error("The status p with the id \"status\" wan't found.");
        }

        this.wifiContainer = <HTMLDivElement>document.querySelector(".WifiContainer .ListContainer");
        if (this.wifiContainer == null)
        {
            throw new Error("The dev container for wifi infos with the id \"WifiContainer\" wan't found.");
        }

        this.wifiInfoTemplate = <HTMLTemplateElement>document.getElementById("wifi-info-template");
        if (this.wifiInfoTemplate == null)
        {
            throw new Error("The template for a wifi info element with the id \"wifi-info-template\" wan't found.");
        }
        
        this.uploadForm.addEventListener("submit", (event) => { this.HandleOnSumitButtonClicked(event); });

        this.HandleOnWifiIntervalElapsed();
        this.wifiInterval = setInterval(() => this.HandleOnWifiIntervalElapsed(), 5000);
    }
    // #endregion

    // #region Destory
    /**
     * Cleans the class up
     */
    public Destory()
    {
        clearInterval(this.wifiInterval);
    }
    // #endregion

    // #region HandleOnSumitButtonClicked
    /**
     * Is called when the submit button is clicked
     *
     * @param event The submit event
     */
    private HandleOnSumitButtonClicked(event: SubmitEvent)
    {
        event.preventDefault();

        const file = this.fileInput.files![0];
        if (!file) return;

        const request = new XMLHttpRequest();
        request.open("PUT", "/api/model3d");
        request.setRequestHeader("Content-Type", "model/gltf-binary");
        this.progress.value = 0;
        this.status.textContent = "Upload wird vorbereitet...";
        this.submitButton.disabled = true;

        request.upload.addEventListener("progress", (uploadEvent) => {
            if (!uploadEvent.lengthComputable) return;

            this.progress.value = Math.round((uploadEvent.loaded / uploadEvent.total) * 100);
            this.status.textContent = `Upload: ${this.progress.value}%`;
        });

        request.addEventListener("load", () => {
            if (request.status >= 200 && request.status < 300) {
                this.progress.value = 0;
                this.status.textContent = "3D-Model erfolgreich hochgeladen.";
            } else {
                this.status.textContent = `Upload fehlgeschlagen (HTTP ${request.status}).`;
            }
            this.submitButton.disabled = false;
        });

        request.addEventListener("error", () => {
            this.status.textContent = "Upload fehlgeschlagen. Verbindung prüfen und erneut versuchen.";
            this.submitButton.disabled = false;
        });

        request.send(file);
    }
    // #endregion

    // #region HandleOnWifiIntervalElapsed
    /**
     * Is called when the interval for displaying the wlans is elapsed
     */
    private HandleOnWifiIntervalElapsed()
    {
        // Skip getting the new reading if the browser is not visiable
        if (document.hidden) {
            return;
        }

        const request = new XMLHttpRequest();
        request.open("GET", "/api/wifi");
        request.setRequestHeader("Content-Type", "application/json");

        request.addEventListener("load", () => {
            if (request.status >= 200 && request.status < 300) {
                let wifis = <Array<WifiInfo>>JSON.parse(request.responseText);

                this.wifiContainer.innerHTML = "";
                wifis = wifis.sort(
                    (a, b) => {
                        if (a.ssid > b.ssid)
                        {
                            return 1;
                        }
                        else if (a.ssid < b.ssid)
                        {
                            return -1;
                        }
                        else
                        {
                            return 0;
                        }
                    }
                );

                for (let wifiInfo of wifis)
                {
                    const wifiInfoElement = this.wifiInfoTemplate.content.cloneNode(true) as DocumentFragment;

                    wifiInfoElement.querySelector(".SSID")!.textContent = wifiInfo.ssid.replaceAll("\"", "");
                    let svgElement = wifiInfoElement.querySelector(".SingalStrength")!;
                    
                    svgElement.classList.remove("Level-1");
                    svgElement.classList.remove("Level-2");
                    svgElement.classList.remove("Level-3");
                    svgElement.classList.remove("Level-4");

                    if (wifiInfo.signal_strength < -80)
                    {
                        svgElement.classList.add("Level-1");
                    }
                    else if (wifiInfo.signal_strength < -70)
                    {
                        svgElement.classList.add("Level-2");
                    }
                    else if (wifiInfo.signal_strength < -55)
                    {
                        svgElement.classList.add("Level-3");
                    }
                    else
                    {
                        svgElement.classList.add("Level-4");
                    }

                    svgElement.setAttribute("title", wifiInfo.signal_strength.toString());

                    this.wifiContainer.appendChild(wifiInfoElement);

                    let optionsElement: HTMLOptionElement | null = null;
                    for (let element of this.selectElement.children)
                    {
                        if (element instanceof HTMLOptionElement &&
                            element.value == wifiInfo.ssid)
                        {
                            optionsElement = element;
                            break;
                        }
                    }

                    if (optionsElement == null)
                    {
                        optionsElement = this.selectElement.appendChild(document.createElement("option"));
                        optionsElement.value = wifiInfo.ssid;
                    }

                    optionsElement.innerText = `${wifiInfo.ssid} (${wifiInfo.signal_strength.toString()})`;
                }
            } else {
                this.status.textContent = `Wifi ermitteln fehlgeschlagen (HTTP ${request.status}).`;
            }
        });

        request.addEventListener("error", () => {
            this.status.textContent = "Wifi ermitteln fehlgeschlagen.";
        });

        request.send();
    }
    // #endregion
}

(<any>window).mainClass = new Main();
window.customElements.define("svg-icon", SvgIcon);