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

export interface Settings {
    main_mesh_name: string,
    lidar_camera_name: string,
    wifi_ssid: string,
    wifi_password: string
    wifi_auth_type: string,
    max_percentage_of_container_to_consider_full: number,
    weight_of_cubic_meter_of_material_in_kg: number,
    content_mesh_material_name: string
}

/**
 * The mode of the system
 */
enum SystemMode {
    /**
     * The system is in the normal mode (connected to a wifi)
     */
    Normal,
    /**
     * The system is in access point mode (has opened a acess point mode)
     */
    AccessPointMode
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
export class SettingsMain
{
    // #region fields
    private readonly uploadForm: HTMLFormElement;
    private readonly modelUploadForm: HTMLFormElement;
    private readonly selectElement: HTMLSelectElement;
    private readonly fileInput: HTMLInputElement;
    private readonly progress: HTMLProgressElement;
    private readonly submitButton: HTMLButtonElement;
    private readonly status: HTMLParagraphElement;
    private readonly wifiContainer: HTMLDivElement;
    private readonly wifiInfoTemplate: HTMLTemplateElement;
    private readonly wifiInterval: number;
    private readonly restartButton: HTMLButtonElement;
    private readonly currentSysteMode: Promise<SystemMode | null>;
    private currentSettings: Promise<Settings | null>;
    // #endregion

    // #region ctor
    /**
     * Initializes the class
     */
    public constructor()
    {
        this.uploadForm = <HTMLFormElement>document.getElementById("settings-form");
        if (this.uploadForm == null)
        {
            throw new Error("The upload form with the id \"settings-form\" wasn't found.");
        }
        this.modelUploadForm = <HTMLFormElement>document.getElementById("model-upload");
        if (this.modelUploadForm == null)
        {
            throw new Error("The 3d model upload form with the id \"model-upload\" wasn't found.");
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

        this.restartButton = <HTMLButtonElement>document.getElementById("restart-system-button");
        if (this.restartButton == null)
        {
            throw new Error("The restart button with the id \"restart-system-button\" wan't found.");
        }
        
        this.modelUploadForm.addEventListener("submit", (event) => { this.HandleOnSumitButtonClicked(event); });

        this.HandleOnWifiIntervalElapsed(true);
        this.wifiInterval = setInterval(() => this.HandleOnWifiIntervalElapsed(false), 5000);

        this.uploadForm.onsubmit = (e) => this.HandleOnSettingsFormSubmit(e);

        this.currentSysteMode = this.GetCurrentSystemMode();
        this.currentSettings = SettingsMain.GetCurrentSettings();
        this.currentSettings.then(
            (settings) => {
                let wifi_ssid = "";
                let main_mesh_name = "Main";
                let lidar_camera_name = "Lidar";
                let max_percentage_of_container_to_consider_full = 100;
                let weight_of_cubic_meter_of_material_in_kg = 650;
                let content_mesh_material_name = "ContentMaterial";

                if (settings != null) {
                    wifi_ssid = settings.wifi_ssid;
                    main_mesh_name = settings.main_mesh_name;
                    lidar_camera_name = settings.lidar_camera_name;
                    max_percentage_of_container_to_consider_full = settings.max_percentage_of_container_to_consider_full * 100;
                    weight_of_cubic_meter_of_material_in_kg = settings.weight_of_cubic_meter_of_material_in_kg;
                    content_mesh_material_name = settings.content_mesh_material_name;
                }

                (this.uploadForm.elements.namedItem("wifi_name_and_auth_type")! as HTMLSelectElement).value = wifi_ssid;
                (this.uploadForm.elements.namedItem("main_mesh_name")! as HTMLInputElement).value = main_mesh_name;
                (this.uploadForm.elements.namedItem("lidar_camera_name")! as HTMLInputElement).value = lidar_camera_name;
                (this.uploadForm.elements.namedItem("max_percentage_of_container_to_consider_full")! as HTMLInputElement).value = max_percentage_of_container_to_consider_full.toString();
                (this.uploadForm.elements.namedItem("weight_of_cubic_meter_of_material_in_kg")! as HTMLInputElement).value = weight_of_cubic_meter_of_material_in_kg.toString();
                (this.uploadForm.elements.namedItem("content_mesh_material_name")! as HTMLInputElement).value = content_mesh_material_name;
            }
        );
        this.restartButton.onclick = (e) => this.HandleOnRestartButtonClicked(e);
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

    // #region GetCurrentSettings
    /**
     * Get the current active setting on the server.
     * If there doesn't have settings yet it will return null.
     * 
     * @returns Return the settings or null if no settings are set.
     */
    public static async GetCurrentSettings(): Promise<Settings | null>
    {
        let response = await fetch("/api/settings");

        if (response.ok == false)
        {
            console.log("Coun't get the current settings (%s). Skipping...", response.statusText);
            return null;
        }

        let json = await response.text();

        return JSON.parse(json);
    }
    // #endregion

    // #region GetCurrentSystemMode
    /**
     * Gets the current system mode
     * 
     * @returns Return the system mode
     */
    private async GetCurrentSystemMode(): Promise<SystemMode | null>
    {
        let response = await fetch("/api/system-mode");

        if (response.ok == false)
        {
            console.log("Coun't get the current settings (%s). Skipping...", response.statusText);
            return null;
        }

        let bodyText = <"Normal" | "AccessPointMode">(await response.text());

        if (bodyText == "Normal")
        {
            return SystemMode.Normal;
        }
        else if (bodyText == "AccessPointMode")
        {
            return SystemMode.AccessPointMode;
        }
        else
        {
            throw new Error("Unknown System mode received: \"%s\".", bodyText);
        }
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
     * 
     * @param firstRun If this function is run for the first time.
     */
    private HandleOnWifiIntervalElapsed(firstRun: boolean)
    {
        // Skip getting the new reading if the browser is not visiable
        if (document.hidden) {
            return;
        }

        const request = new XMLHttpRequest();
        request.open("GET", "/api/wifi");
        request.setRequestHeader("Content-Type", "application/json");

        request.addEventListener("load", async () => {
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

                    wifiInfo.ssid = wifiInfo.ssid.replaceAll('"', "");

                    wifiInfoElement.querySelector(".SSID")!.textContent = wifiInfo.ssid;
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
                    let expected_value = `${wifiInfo.ssid.replaceAll("\"", "")};${wifiInfo.auth_method}`;
                    for (let element of this.selectElement.children)
                    {
                        if (element instanceof HTMLOptionElement &&
                            element.value == expected_value)
                        {
                            optionsElement = element;
                            break;
                        }
                    }

                    if (optionsElement == null)
                    {
                        optionsElement = this.selectElement.appendChild(document.createElement("option"));
                        optionsElement.value = expected_value;
                    }

                    optionsElement.innerText = `${wifiInfo.ssid} (${wifiInfo.signal_strength.toString()}dBm)`;

                    if (firstRun && (await this.currentSettings)?.wifi_ssid == wifiInfo.ssid)
                    {
                        optionsElement.selected = true;
                    }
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

    // #region HandleOnSettingsFormSubmit
    /**
     * Is called when the submit button for the setings form is clicked.
     * Sends the settings to the server.
     * 
     * @param event The event
     */
    private async HandleOnSettingsFormSubmit(event: SubmitEvent): Promise<void>
    {
        event.preventDefault();

        const formData = new FormData(this.uploadForm);

        let wifi_name_and_auth_type = formData.get("wifi_name_and_auth_type");
        let wifi_password = formData.get("wifi_password");
        let main_mesh_name = formData.get("main_mesh_name");
        let lidar_camera_name = formData.get("lidar_camera_name");
        let max_percentage_of_container_to_consider_full = parseFloat(formData.get("max_percentage_of_container_to_consider_full")?.toString() ?? "");
        let weight_of_cubic_meter_of_material_in_kg = parseFloat(formData.get("weight_of_cubic_meter_of_material_in_kg")?.toString() ?? "");
        let content_mesh_material_name = formData.get("content_mesh_material_name");

        let errors = new Array<string>();

        if (wifi_name_and_auth_type == null)
        {
            errors.push("Wifi-Name muss ausgefüllt sein.");
        }
        if (wifi_password == null)
        {
            errors.push("Wifi-Passwort muss ausgefüllt sein.");
        }
        if (main_mesh_name == null)
        {
            errors.push("Der Name vom Container im 3D-Model muss ausgefüllt sein.");
        }
        if (lidar_camera_name == null)
        {
            errors.push("Der Name von der Kamera die das Lidar darstellt im 3D-Model muss ausgefüllt sein.");
        }
        if (max_percentage_of_container_to_consider_full == null ||
            isNaN(max_percentage_of_container_to_consider_full))
        {
            errors.push("Die max % ab wann der Container als voll gillt, muss gefüllt sein.");
        }
        if (weight_of_cubic_meter_of_material_in_kg == null ||
            isNaN(weight_of_cubic_meter_of_material_in_kg))
        {
            errors.push("Die Kg pro m³ Füllmasse, muss gefüllt sein.");
        }
        if (content_mesh_material_name == null)
        {
            errors.push("Der Name Material, dass für die Füllung im Container verwendet werden soll muss gefüllt sein.");
        }

        if (errors.length > 0)
        {
            this.status.innerText = errors.join("\n");
            return;
        }

        let split = wifi_name_and_auth_type!.toString().split(";");
        let wifi_name = split[0]!;
        let auth_type = split[1]!;

        let settings: Settings = {
            wifi_ssid: wifi_name,
            wifi_auth_type: auth_type,
            wifi_password: wifi_password!.toString(),
            main_mesh_name: main_mesh_name!.toString(),
            lidar_camera_name: lidar_camera_name!.toString(),
            max_percentage_of_container_to_consider_full: max_percentage_of_container_to_consider_full! / 100,
            weight_of_cubic_meter_of_material_in_kg: weight_of_cubic_meter_of_material_in_kg!,
            content_mesh_material_name: content_mesh_material_name!.toString()
        };

        try {
            const response = await fetch("/api/settings", {
                method: "PUT",
                headers: {
                    "Content-Type": "application/json"
                },
                body: JSON.stringify(settings)
            });

            if (!response.ok) {
                const errorMessage = await response.text();

                this.status.innerText =
                    `Error while saving the settings: ${errorMessage}`;
                return;
            }

            this.status.innerText = "Settings saved successfully.";

            if ((await this.currentSysteMode) == SystemMode.AccessPointMode)
            {
                alert("Die Wlan-Konfiguration wurde gespeichert. Sie müssen das System mit dem Button neu starten damit die Konfiguration aktiv wird.");
            }
            else
            {
                alert("Die Wlan-Konfiguration wurde gespeichert wird aber erst nach dem neustart aktiv. Sie können das System neustarten mit Button \"System neustarten\".");
            }
        }
        catch (error) {
            this.status.innerText =
                `Error while saving the settings: ${error}`;
        }
    }
    // #endregion

    // #region HandleOnRestartButtonClicked
    /**
     * Is called when the system restart button is clicked.
     * The user is then asked to confirm it. If the user does
     * the command to restart the system will be send
     * 
     * @param event The event
     */
    private HandleOnRestartButtonClicked(event: PointerEvent)
    {
        event.preventDefault();

        if (confirm("Das Gerät neu starten?") == false)
        {
            return;
        }

        const request = new XMLHttpRequest();
        request.open("PUT", "/api/restart-system");

        request.onerror = (_) => {
            this.status.innerText = `Error while sending the restart request: ${request.responseText}`;
        };

        request.send();
    }
    // #endregion
}

window.onload = () => {
    (<any>window).mainClass = new SettingsMain();
    window.customElements.define("svg-icon", SvgIcon);
}