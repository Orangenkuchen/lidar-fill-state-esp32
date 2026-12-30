import { Chart } from "chart.js/auto";
import { SettingsMain, type Settings } from "../settings/settings.js";
import "chartjs-adapter-date-fns";

/**
 * A measurement point
 */
interface DataPoint
{
    /**
     * The timestamp of the data point.
     */
    timestamp: Date

    /**
     * The volume of the content in m³.
     */
    volume_m3: number,

    /**
     * The distance to the floor of the container in m.
     */
    distance_to_floor: number,

    /**
     * The distance to the ceiling of the container in m.
     */
    distance_to_ceiling: number,

    /**
     * The temperature of the lidar sensor in °C.
     */
    sensor_temperature_celcius: number
}

interface LineChartDataPoint extends Omit<DataPoint, "timestamp">
{
    /**
     * The weight of the content in the container in tons
     */
    x: Date,
    y: number
}

interface LidarFillState
{
    /**
     * The volume of the container in m³.
     */
    container_volume_m3: number,

    /**
     * The volume of the content of the container in m³.
     */    
    volume_m3: number,

    /**
     * The weight in kilograms of the content in the container.
     */
    weight_kg: number,

    /**
     * The distance from the content in the container to the ceiling.
     */
    distance_to_ceiling_m: number,

    /**
     * The distance from the content in the container to the floor.
     */
    distance_to_floor_m: number
}

class HistoryMain
{
    // #region fields
    /**
     * The canvas for the line chart diagram
     */
    private readonly lineChartCanvasElement: HTMLCanvasElement;

    /**
     * The canvas for the bar chart diagram
     */
    private readonly barChartCanvasElement: HTMLCanvasElement;

    /**
     * The button to go the previous year
     */
    private readonly previousYearButtonElement: HTMLButtonElement;

    /**
     * The button to go the next year
     */
    private readonly nextYearButtonElement: HTMLButtonElement;

    /**
     * The span for the current year
     */
    private readonly yearSpanElement: HTMLSpanElement;

    /**
     * The last measurment of the lidar
     */
    private readonly lastMeasurement: Promise<LidarFillState>;

    /**
     * The settings
     */
    private readonly settings: Promise<Settings | null>;

    /**
     * The dataset of the bar chart for the tons of content in the container
     */
    private readonly tonsInContainerDataPoints: Array<LineChartDataPoint>;

    /**
     * The dataset of the bar chart for the tons of content that were added or removed from the container
     */
    private readonly tonsOfInOutputPerMonth: Array<number | null>;

    /**
     * The chart for the Bar-Chart
     */
    private barChart: Chart<"bar", Array<number | null>, string> | null;

    /**
     * The chart for the Line-Chart
     */
    private lineChart: Chart<"line", LineChartDataPoint[], string> | null;
    
    /**
     * The data of the current year
     */
    private dataOfCurrentYear: Array<DataPoint>;
    // #endregion

    // #region ctor
    /**
     * Initializes the class
     */
    public constructor()
    {
        this.barChart = null;
        this.lineChart = null;
        this.dataOfCurrentYear = new Array<DataPoint>();
        this.CurrentYear = new Date().getFullYear();
        this.tonsOfInOutputPerMonth = new Array<number | null>();
        this.tonsInContainerDataPoints = new Array<LineChartDataPoint>();

        let lineChartCanvasElement = <HTMLCanvasElement>document.querySelector("canvas.LineChart");
        let barChartCanvasElement = <HTMLCanvasElement>document.querySelector("canvas.BarChart");
        let previousYearButtonElement = <HTMLButtonElement>document.querySelector(".PreviousYear");
        let nextYearButtonElement = <HTMLButtonElement>document.querySelector(".NextYear");
        let yearSpanElement = <HTMLSpanElement>document.querySelector("span.Year");

        if (lineChartCanvasElement == null)
        {
            throw new Error("Canvas element for the line chart couldn't be found. Can't initilise the bar chart diagram.");
        }
        if (barChartCanvasElement == null)
        {
            throw new Error("Canvas element for the bar chart couldn't be found. Can't initilise the bar chart diagram.");
        }
        if (previousYearButtonElement == null)
        {
            throw new Error("Button to go to the previous year wasn't found. Can't initilise the bar chart diagram.");
        }
        if (nextYearButtonElement == null)
        {
            throw new Error("Button to go to the next year wasn't found. Can't initilise the bar chart diagram.");
        }
        if (yearSpanElement == null)
        {
            throw new Error("Span to display the current year in wasn't found. Can't initilise the bar chart diagram.");
        }

        this.lineChartCanvasElement = lineChartCanvasElement;
        this.barChartCanvasElement = barChartCanvasElement;
        this.previousYearButtonElement = previousYearButtonElement;
        this.nextYearButtonElement = nextYearButtonElement;
        this.yearSpanElement = yearSpanElement;

        this.lastMeasurement = this.GetCurrentMeasurement();
        this.settings = SettingsMain.GetCurrentSettings();
    }
    // #endregion

    // #region CurrentYear
    /**
     * The current year to display
     */
    public CurrentYear: number;
    // #endregion

    // #region Initialize
    /**
     * Initializes the diagramms of the site
     */
    public async Initialize(): Promise<void>
    {
        this.previousYearButtonElement.onclick = async () => {
            this.CurrentYear--;

            await this.GetDataAndDisplay();
        };
        this.nextYearButtonElement.onclick = async () => {
            this.CurrentYear++;

            await this.GetDataAndDisplay();
        };

        let settings = await this.settings;

        if (settings == null)
        {
            throw new Error("The settings are not set yet. Can't display the history.")
        }
        
        let maxWeightInKilogGramms = (await this.lastMeasurement).container_volume_m3 * settings.max_percentage_of_container_to_consider_full * settings.weight_of_cubic_meter_of_material_in_kg;

        this.lineChart = new Chart(
            this.lineChartCanvasElement,
            {
                type: 'line',
                data: {
                    datasets: [
                        {
                            label: 'Tonnen im Speicher',
                            data: this.tonsInContainerDataPoints,
                            pointRadius: 0,
                            pointHitRadius: 20,
                            pointHoverRadius: 5,
                            borderWidth: 2,
                            tension: 0
                        }
                    ]
                },
                options: {
                    scales: {
                        x: {
                            type: 'time',
                            time: {
                                unit: 'hour',
                                displayFormats: {
                                    hour: 'dd.MM.yyyy HH:mm'
                                }
                            }
                        },
                        y: {
                            beginAtZero: true,
                            suggestedMax: maxWeightInKilogGramms / 1000
                        }
                    },
                    plugins: {
                        tooltip: {
                            callbacks: {
                                label: (context) => {
                                    const point = context.raw as LineChartDataPoint;

                                    return [
                                        `Gewicht: ${point.y.toFixed(2)} t`,
                                        `Volumen: ${point.volume_m3.toFixed(2)} m³`,
                                        `Abstand Decke: ${point.distance_to_ceiling.toFixed(2)} m`,
                                        `Abstand Boden: ${point.distance_to_floor.toFixed(2)} m`,
                                        `Temperatur: ${point.sensor_temperature_celcius} °C`
                                    ];
                                }
                            }
                        }
                    }
                }
            }
        );

        this.barChart = new Chart(
            this.barChartCanvasElement,
            {
                type: 'bar',
                data: {
                    labels: [
                        this.GetLocalizedMonthName(0), this.GetLocalizedMonthName(1), this.GetLocalizedMonthName(2), 
                        this.GetLocalizedMonthName(3), this.GetLocalizedMonthName(4), this.GetLocalizedMonthName(5), 
                        this.GetLocalizedMonthName(6), this.GetLocalizedMonthName(7), this.GetLocalizedMonthName(8), 
                        this.GetLocalizedMonthName(9), this.GetLocalizedMonthName(10), this.GetLocalizedMonthName(11)
                    ],
                    datasets: [
                        {
                            label: 'Eingang/Verbrauch',
                            data: this.tonsOfInOutputPerMonth,
                            borderWidth: 1,
                            backgroundColor: (context) => {
                                const value = context.raw as number;
                                return value >= 0
                                    ? 'rgba(46, 204, 113, 0.7)'  // Green
                                    : 'rgba(231, 76, 60, 0.7)';   // Red
                            },
                            borderColor: (context) => {
                                const value = context.raw as number;
                                return value >= 0
                                    ? 'rgb(46, 204, 113)'
                                    : 'rgb(231, 76, 60)';
                            }
                        }
                    ]
                },
                options: {
                    scales: {
                        y: {
                            beginAtZero: true,
                            suggestedMax: maxWeightInKilogGramms / 1000
                        }
                    },
                    plugins: {
                        tooltip: {
                            callbacks: {
                                label: (context) => {
                                    let tons = <number>context.raw;
                                    let label: string;

                                    if (tons >= 0)
                                    {
                                        label = "Eingang";
                                    }
                                    else
                                    {
                                        label = "Verbrauch";
                                    }

                                    return [
                                        `${label}: ${tons.toFixed(2)} t`
                                    ];
                                }
                            }
                        }
                    }
                }
            }
        );

        await this.GetDataAndDisplay();
    }
    // #endregion

    // #region GetDataAndDisplay
    /**
     * Gets the history data and displays them in the charts
     */
    private async GetDataAndDisplay(): Promise<void>
    {
        this.yearSpanElement.innerText = this.CurrentYear.toString();

        let settings = await this.settings;

        if (settings == null)
        {
            throw new Error("The settings are not set yet. Can't display the history.")
        }

        this.dataOfCurrentYear = await this.GetHistoryDataForYear(this.CurrentYear);

        this.tonsInContainerDataPoints.length = 0;
        this.tonsOfInOutputPerMonth.length = 0;
        let lastElement: DataPoint | null = null;
        let earliestContentOfCurrentMonth = 0;
        let latestContentOfCurrentMonth = 0;

        let add_data_with_left_pad = (currentElement: DataPoint) => {
            let missingDataPoints = currentElement.timestamp.getMonth() - this.tonsOfInOutputPerMonth.length;

            for (let i = 0; i < missingDataPoints; i++)
            {
                this.tonsOfInOutputPerMonth.push(null);
            }

            this.tonsOfInOutputPerMonth.push((earliestContentOfCurrentMonth - latestContentOfCurrentMonth) / 1000);
        }

        for (let dataPoint of this.dataOfCurrentYear)
        {
            if (lastElement == null)
            {
                earliestContentOfCurrentMonth = dataPoint.volume_m3 * settings.weight_of_cubic_meter_of_material_in_kg;
            }
            else if (lastElement.timestamp.getFullYear() == dataPoint.timestamp.getFullYear() &&
                lastElement.timestamp.getMonth() != dataPoint.timestamp.getMonth())
            {
                add_data_with_left_pad(lastElement);

                earliestContentOfCurrentMonth = dataPoint.volume_m3 * settings.weight_of_cubic_meter_of_material_in_kg;
            }

            latestContentOfCurrentMonth = dataPoint.volume_m3 * settings.weight_of_cubic_meter_of_material_in_kg;

            this.tonsInContainerDataPoints.push(
                {
                    x: dataPoint.timestamp,
                    y: dataPoint.volume_m3 * settings.weight_of_cubic_meter_of_material_in_kg / 1000,
                    distance_to_ceiling: dataPoint.distance_to_ceiling,
                    distance_to_floor: dataPoint.distance_to_floor,
                    sensor_temperature_celcius: dataPoint.sensor_temperature_celcius,
                    volume_m3: dataPoint.volume_m3
                }
            );

            lastElement = dataPoint;
        }

        if (lastElement != null)
        {
            add_data_with_left_pad(lastElement);
        }

        this.tonsOfInOutputPerMonth.push((earliestContentOfCurrentMonth - latestContentOfCurrentMonth) / 1000);

        this.barChart?.update();
        this.lineChart?.update();
    }
    // #endregion

    // #region GetHistoryDataForYear
    /**
     * Get the history data for the year
     * 
     * @param year The year to get
     * @returns Returns the history data for the year
     */
    private async GetHistoryDataForYear(year: number): Promise<Array<DataPoint>>
    {
        let from = new Date(this.CurrentYear, 0, 1);
        let till = new Date(this.CurrentYear + 1, 0, 1);

        const params = new URLSearchParams({
            from: from.toISOString(),
            till: till.toISOString()
        });

        let response = await fetch(`/api/history?${params}`);

        if (response.ok == false) {
            throw new Error(`Error while getting the history data for the year ${year}: ${response.status} - ${response.statusText}`);
        }

        let json_text = await response.text();

        let result = <Array<DataPoint>>JSON.parse(
            json_text,
            (key, value) => {
                if (key == "timestamp")
                {
                    value = new Date((<string>value).replaceAll("\"", ""));
                }

                return value;
            }
        );

        return result.sort(
            (a, b) =>
            {
                if (a.timestamp > b.timestamp)
                {
                    return 1;
                }
                else if (a.timestamp < b.timestamp)
                {
                    return -1;
                }
                else
                {
                    return 0;
                }
            }
        );
    }
    // #endregion

    // #region GetCurrentMeasurement
    /**
     * Gets the current lidar measurement
     * 
     * @returns Return the measurment
     */
    private async GetCurrentMeasurement(): Promise<LidarFillState>
    {
        let response = await fetch("/api/fill-state");

        if (response.ok == false) {
            throw new Error(`Error while getting the current measurement: ${response.status} - ${response.statusText}`);
        }

        let json_text = await response.text();

        return JSON.parse(json_text);
    }
    // #endregion

    // #region GetLocalizedMonthName
    /**
     * Gets the localized name of the month
     * 
     * @param month The number of the month
     * @returns The localized name of the month
     */
    private GetLocalizedMonthName(month: number): string {
        return new Date(2000, month, 1).toLocaleString('default', { month: 'long' });
    }
    // #endregion
}

window.onload = () => {
    let mainClass = new HistoryMain();
    (<any>window).hisotryClass = mainClass;

    mainClass.Initialize();
}