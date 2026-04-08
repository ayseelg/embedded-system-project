#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdbool.h"
#include "math.h"

#include "main.h"
#include "stdbool.h"
#include "math.h"

/* === Global Değişkenler === */

// ADC değerleri
uint32_t akim_adc = 0;
uint32_t voltaj_adc = 0;
uint32_t hiz_adc = 0;
uint32_t sicaklik_adc = 0;

// Gerçek ölçülen değerler
double akimDegeri = 0;
double voltajDegeri = 0;
double sicaklikDegeri = 0;
double donusSayaci = 0;

// Durum değişkenleri
bool calismaDurumu = false;
bool guc_izin = false;

// Hall sensörü durumları ve yön bilgisi
bool A_durumu = false;
bool B_durumu = false;
bool C_durumu = false;
bool yon_ileri_mi = true;

// Adım ve zaman sayaçları
uint32_t adim = 1;
uint32_t onceki_adim = 1;
uint32_t onceki_tick = 0;
uint32_t adc_yazma_sayaci = 0;
uint32_t adc_okuma_sayaci = 0;
uint32_t devir_hizi = 0;

// Zamanlayıcı sayaçları
volatile uint32_t sistem_MikroSaniye = 0;
volatile uint32_t sistem_MiliSaniye = 0;

// PWM ve zamanlama kontrolü
uint32_t pwm_degeri = 0;
uint32_t pot_hiz_pwm_degeri = 0;
uint32_t onceki_artirma_zamani = 0;
uint32_t onceki_azaltma_zamani = 0;
uint32_t onceki_gonderme_zamani = 0;
uint32_t onceki_adim_zamani = 0;
uint32_t adim_degisim_suresi = 10;

// CAN haberleşme
uint8_t canVeriGonder[4];
uint32_t canGondermeKutusu;
CAN_TxHeaderTypeDef canGonderBasligi;
CAN_FilterTypeDef canFiltreYapilandirma;
CAN_RxHeaderTypeDef canAlmaBasligi;

// Donanım tanımları (HAL yapılandırmaları)
ADC_HandleTypeDef adcHandle1;
CAN_HandleTypeDef canHandle;
TIM_HandleTypeDef timPwmHandle1;
TIM_HandleTypeDef timBaseHandle4;

/* === Yardımcı Fonksiyonlar === */

// ADC değerini başka aralığa dönüştür
long aralikDonustur(long deger, long giris_min, long giris_max, long cikis_min, long cikis_max) {
    return (deger - giris_min) * (cikis_max - cikis_min) / (giris_max - giris_min) + cikis_min;
}

// Termistör ADC değerinden sıcaklık hesabı (NTC için Steinhart-Hart)
double termistordenSicaklikHesapla(uint32_t sicaklik_adc_degeri) {
    double sicaklik_log;
    sicaklik_log = log(((40960000 / sicaklik_adc_degeri) - 10000));
    double sicaklik_kelvin = 1.0 / (0.001129148 + (0.000234125 + (0.0000000876741 * sicaklik_log * sicaklik_log)) * sicaklik_log);
    return sicaklik_kelvin - 273.15;
}

/* === Motor Başlangıç Adımı Fonksiyonu === */

void ilk_adim(void) {
    // Hall sensörlerini oku
    if (yon_ileri_mi) {
        B_durumu = HAL_GPIO_ReadPin(HAL_A_L_GPIO_Port, HAL_A_L_Pin);
        C_durumu = HAL_GPIO_ReadPin(HAL_B_L_GPIO_Port, HAL_B_L_Pin);
        A_durumu = HAL_GPIO_ReadPin(HAL_C_L_GPIO_Port, HAL_C_L_Pin);
    } else {
        C_durumu = HAL_GPIO_ReadPin(HAL_A_L_GPIO_Port, HAL_A_L_Pin);
        A_durumu = HAL_GPIO_ReadPin(HAL_B_L_GPIO_Port, HAL_B_L_Pin);
        B_durumu = HAL_GPIO_ReadPin(HAL_C_L_GPIO_Port, HAL_C_L_Pin);
    }

    // Hall kombinasyonuna göre adım belirle
    if (A_durumu && !B_durumu && C_durumu)       adim = 4;
    else if (A_durumu && !B_durumu && !C_durumu) adim = 5;
    else if (A_durumu && B_durumu && !C_durumu)  adim = 6;
    else if (!A_durumu && B_durumu && !C_durumu) adim = 1;
    else if (!A_durumu && B_durumu && C_durumu)  adim = 2;
    else if (!A_durumu && !B_durumu && C_durumu) adim = 3;
    else                                         adim = 0;

    // Motor sürüş sinyalleri (PWM ve GPIO) — 6-step kontrol
    switch (adim) {
        case 0:
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, GPIO_PIN_RESET);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
            break;

        case 1:
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, GPIO_PIN_SET);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, pwm_degeri);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
            break;

        case 2:
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, GPIO_PIN_SET);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, pwm_degeri);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
            break;

        case 3:
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, GPIO_PIN_SET);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, pwm_degeri);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
            break;

        case 4:
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_SET);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, pwm_degeri);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
            break;

        case 5:
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_SET);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, pwm_degeri);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
            break;

        case 6:
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, GPIO_PIN_SET);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, pwm_degeri);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
            break;
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) { 
    // Mikrosaniye cinsinden zaman sayacı
    sistem_MikroSaniye++;

    if(sistem_MikroSaniye % 1000 == 0) { // Her 1000 mikrosaniyede (1 ms) milisaniye sayacını artır
        sistem_MiliSaniye++;
        HAL_GPIO_TogglePin(TEST_LED_GPIO_Port, TEST_LED_Pin); // Test LED'i yakıp söndür

        if(onceki_adim_zamani == adim) { // Önceki adım zamanı, mevcut adımla aynı ise
            devir_hizi = 0; // Motor durdu, devir hızını sıfırla
        }
        onceki_adim_zamani = adim; // Önceki adım zamanını güncelle
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) { // GPIO Kesme (Interrupt) Fonksiyonu
    // Aşırı akım algılandıysa korumaya al
    if(HAL_GPIO_ReadPin(OV_C_DETECT_GPIO_Port, OV_C_DETECT_Pin)) {
        HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 1);  // Mosfet sürücüsünü kapat (ana güç kes)
        guc_izin = false;  // Güç iznini kapat
    }

    // Motor yönü kontrolü
    if(yon_ileri_mi) {  // İleri yön ise
        B_durumu = HAL_GPIO_ReadPin(HAL_A_L_GPIO_Port, HAL_A_L_Pin); // Hall sensörü B durumu
        C_durumu = HAL_GPIO_ReadPin(HAL_B_L_GPIO_Port, HAL_B_L_Pin); // Hall sensörü C durumu
        A_durumu = HAL_GPIO_ReadPin(HAL_C_L_GPIO_Port, HAL_C_L_Pin); // Hall sensörü A durumu
    } else {  // Geri yön ise
        C_durumu = HAL_GPIO_ReadPin(HAL_A_L_GPIO_Port, HAL_A_L_Pin); // Hall sensörü C durumu
        A_durumu = HAL_GPIO_ReadPin(HAL_B_L_GPIO_Port, HAL_B_L_Pin); // Hall sensörü A durumu
        B_durumu = HAL_GPIO_ReadPin(HAL_C_L_GPIO_Port, HAL_C_L_Pin); // Hall sensörü B durumu
    }

    // Adım değişim süresi kontrolü
    if(sistem_MikroSaniye - onceki_adim_zamani >= adim_degisim_suresi) {
        onceki_adim_zamani = sistem_MikroSaniye;  // Son adım değişim zamanını güncelle

        // Hall sensörlerine göre yeni adımı belirle
        if(A_durumu && !B_durumu && C_durumu) {       // 101
            adim = 4;
            devir_hizi = 60000 / ((HAL_GetTick() - onceki_tick) * 16); // RPM hesapla
            onceki_tick = HAL_GetTick();
        }
        if(A_durumu && !B_durumu && !C_durumu) {      // 100
            adim = 5;
        }
        if(A_durumu && B_durumu && !C_durumu) {       // 110
            adim = 6;
        }
        if(!A_durumu && B_durumu && !C_durumu) {      // 010
            adim = 1;
        }
        if(!A_durumu && B_durumu && C_durumu) {       // 011
            adim = 2;
        }
        if(!A_durumu && !B_durumu && C_durumu) {      // 001
            adim = 3;
        }

        // Adım değişim kontrolü
        if((((onceki_adim + 4) % 6) + 1) == adim) {
            onceki_adim = adim;
            donusSayaci = 0;
        } else {
            donusSayaci++;
            if(donusSayaci >= 2) {
                // İki adım farklıysa sayacı sıfırla veya diğer işlem
                // adim = 0; // Opsiyonel
            }
        }

        // Adıma göre motor sürme işlemi
        switch(adim) {
            case 0:
                HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); // CL = Düşük (Kapalı)
                HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); // AL = Düşük (Kapalı)
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0); // BH = Düşük
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0); // CH = Düşük
                HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 0);    // BL = Düşük
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0); // AH = Düşük PWM
                break;
            case 1:
                HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0);
                HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
                HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 1);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, pwm_degeri);
                break;
            case 2:
                HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 0);
                HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
                HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, pwm_degeri);
                break;
            case 3:
                HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 0);
                HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
                HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, pwm_degeri);
                break;
            case 4:
                HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 0);
                HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
                HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, pwm_degeri);
                break;
            case 5:
                HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 0);
                HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
                HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, pwm_degeri);
                break;
            case 6:
                HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0);
                HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
                HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 1);
                __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, pwm_degeri);
                break;
        }
    } else {
        // Adım değişim süresi geçmediyse motoru kapat
        HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0);
        HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0);
        __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_3, 0);
        __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_2, 0);
        HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_In_Pin, 0);
        __HAL_TIM_SetCompare(&timPwmHandle1, TIM_CHANNEL_1, 0);
    }
}

void motor_kontrol(void) {
    if(speedInPwvmValue >= 50) {  // Motoru çalıştırmak için potansiyometre değerini kontrol et
        HAL_GPIO_WritePin(RELAY_ON_OFF_GPIO_Port, RELAY_ON_OFF_Pin, 1); // Röleyi aç

        if(speedInPwvmValue >= 300) { // Potansiyometre değeri 300'den büyükse motoru çalıştır
            pot_hiz_pwm_degeri = aralikDonustur(speedInPwvmValue - 300, 0, 4095, 50, 999); // Potansiyometre değerini PWM değerine dönüştür

            if(voltajDegeri > 80 || voltajDegeri < 15) { // Voltaj değerini kontrol et
                HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 1);  // Mosfet sürücüsünü kapat (güç kes)
            }

            if(!HAL_GPIO_ReadPin(HAL_A_L_GPIO_Port, HAL_A_L_Pin) &&
               !HAL_GPIO_ReadPin(HAL_B_L_GPIO_Port, HAL_B_L_Pin) &&
               !HAL_GPIO_ReadPin(HAL_C_L_GPIO_Port, HAL_C_L_Pin)) {
                HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 1);  // Eğer tüm Hall sensörleri düşükse sürücüyü kapat
            }

            if(sicaklikDegeri >= 70) {  // Sıcaklık değerini kontrol et
                HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 1);  // Sıcaklık yüksekse sürücüyü kapat
            }

            if(akimDegeri >= 35) {  // Akım değerini kontrol et
                HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 1);  // Akım yüksekse sürücüyü kapat
            }

            if(pwm_degeri < pot_hiz_pwm_degeri && calismaDurumu) {  // PWM değeri potansiyometreden küçükse artır
                if(HAL_GetTick() - onceki_artirma_zamani >= 10) { // PWM artırma aralığı kontrolü
                    pwm_degeri++;
                    onceki_artirma_zamani = HAL_GetTick(); // Son artırma zamanını güncelle
                }
            } else {
                pwm_degeri = aralikDonustur(speedInPwvmValue - 300, 0, 4095, 50, 999);
            }

            if(pwm_degeri >= 900) {  // PWM değeri 900'ü geçmesin
                pwm_degeri = 900;
            }
        }

        if(!calismaDurumu) { // Motor çalışmıyorsa
            calismaDurumu = true; // Motoru çalıştır
            HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 0); // Mosfet sürücüsünü aç
            HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0);   // AL pini kapalı
            HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0);   // BL pini kapalı
            HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0);   // CL pini kapalı
            pwm_degeri = 0;
            HAL_Delay(10);

            if(devir_hizi == 0) {  // Motor durduğunda adım sayısını sıfırla
                yon_ileri_mi = HAL_GPIO_ReadPin(FRW_RW_L_GPIO_Port, FRW_RW_L_Pin);  // Motor yönünü oku
            }
        }

        if(devir_hizi < 5) {
            first_step(); // Motoru ilk adımda çalıştır
        }

    } else if(calismaDurumu) { // Potansiyometre 50'nin altındaysa motoru durdur
        pwm_degeri = 0; // PWM değerini sıfırla (motoru durdur)
        HAL_GPIO_WritePin(RELAY_ON_OFF_GPIO_Port, RELAY_ON_OFF_Pin, 0); // Röleyi kapat
        HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 1);           // Mosfet sürücüsünü kapat
        calismaDurumu = false;  // Motor durumunu durdur olarak ayarla
    }
}

void ADC_Kanal3_Sec(void) {
    ADC_ChannelConfTypeDef sConfig = {0};
    /** Seçilen ADC kanalının yapılandırılması, sırası ve örnekleme süresi */
    sConfig.Channel = ADC_CHANNEL_3;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;

    if (HAL_ADC_ConfigChannel(&adcHandle1, &sConfig) != HAL_OK) {
        Error_Handler();
    }

    HAL_ADC_Start(&adcHandle1);
    HAL_ADC_PollForConversion(&adcHandle1, 1000);

    sicaklik_adc = HAL_ADC_GetValue(&adcHandle1);       // ADC'den sıcaklık değeri alındı
    HAL_ADC_Stop(&adcHandle1);

    sicaklikDegeri = termistordenSicaklikHesapla(sicaklik_adc);  // ADC değerinden sıcaklık hesapla
}

void ADC_Kanal4_Sec(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    /** Seçilen ADC kanalının yapılandırılması, sırası ve örnekleme süresi */
    sConfig.Channel = ADC_CHANNEL_4;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;

    if (HAL_ADC_ConfigChannel(&adcHandle1, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_ADC_Start(&adcHandle1);
    HAL_ADC_PollForConversion(&adcHandle1, 1000);

    akim_adc = HAL_ADC_GetValue(&adcHandle1);        // ADC'den akım değeri alındı
    HAL_ADC_Stop(&adcHandle1);

    akimDegeri = akim_adc * 0.015;                   // ADC değerinden gerçek akım değeri hesaplandı (Amper cinsinden)
}
void ADC_Kanal5_Sec(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    /** Seçilen ADC kanalının yapılandırılması, sırası ve örnekleme süresi */
    sConfig.Channel = ADC_CHANNEL_5;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;

    if (HAL_ADC_ConfigChannel(&adcHandle1, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_ADC_Start(&adcHandle1);
    HAL_ADC_PollForConversion(&adcHandle1, 1000);

    voltaj_adc = HAL_ADC_GetValue(&adcHandle1);       // ADC'den voltaj değeri alındı
    HAL_ADC_Stop(&adcHandle1);

    voltajDegeri = voltaj_adc * 0.04848484848;        // ADC değerinden gerçek voltaj değeri hesaplandı (Volt cinsinden)
}

void ADC_Kanal6_Sec(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    /** Seçilen ADC kanalının yapılandırılması, sırası ve örnekleme süresi */
    sConfig.Channel = ADC_CHANNEL_6;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;

    if (HAL_ADC_ConfigChannel(&adcHandle1, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_ADC_Start(&adcHandle1);
    HAL_ADC_PollForConversion(&adcHandle1, 1000);

    hiz_adc = HAL_ADC_GetValue(&adcHandle1);  // ADC’den hız (potansiyometre) değeri alındı

    HAL_ADC_Stop(&adcHandle1);
}

void canBaslat(void) {  // CAN haberleşme ayarları, potansiyometreden gelen veriye göre
    HAL_CAN_ActivateNotification(&canHandle, CAN_IT_RX_FIFO0_MSG_PENDING);  // CAN bus'tan mesaj geldiğinde (FIFO0 kuyruğu) kesme aktif
    
    canGonderBasligi.DLC = 4;               // Veri uzunluğu 4 byte
    canGonderBasligi.IDE = CAN_ID_STD;      // Standart ID kullanımı
    canGonderBasligi.RTR = CAN_RTR_DATA;    // Veri mesajı
    canGonderBasligi.StdId = 0x0103;        // Mesajın standart ID'si 0x0103
    
    // Filtre parametrelerinin ayarlanması
    canFiltreYapilandirma.FilterActivation = ENABLE;           // Filtreyi etkinleştir
    canFiltreYapilandirma.FilterBank = 0;                      // Filtre bankası 0
    canFiltreYapilandirma.FilterFIFOAssignment = CAN_FILTER_FIFO0; // FIFO0 kuyruğuna ata
    
    canFiltreYapilandirma.FilterIdHigh = 0x0303 << 5;           // Filtre ID yüksek kısmı
    canFiltreYapilandirma.FilterIdLow = 0x0303 << 5;            // Filtre ID düşük kısmı
    canFiltreYapilandirma.FilterMaskIdHigh = 0xFFFF << 5;       // Filtre maskesi yüksek kısmı
    canFiltreYapilandirma.FilterMaskIdLow = 0xFFFF << 5;        // Filtre maskesi düşük kısmı
    
    canFiltreYapilandirma.FilterMode = CAN_FILTERMODE_IDMASK;   // Filtreleme modu ID maskesi
    canFiltreYapilandirma.FilterScale = CAN_FILTERSCALE_32BIT;  // Filtre ölçeği 32 bit

    HAL_CAN_ConfigFilter(&canHandle, &canFiltreYapilandirma);   // Filtreyi yapılandır
    HAL_CAN_Start(&canHandle);                                  // CAN haberleşmesini başlat
}

void canMesajGonder(void) {
    uint16_t devirSayisiBytes = (uint16_t)RpmValue;
    uint8_t devirSayisiAltByte = devirSayisiBytes & 0xFF;
    uint8_t devirSayisiUstByte = (devirSayisiBytes >> 8) & 0xFF;

    canVeriGonder[0] = devirSayisiAltByte;
    canVeriGonder[1] = devirSayisiUstByte;

    uint8_t akimDegeri8bit = (uint8_t)currentValue;
    canVeriGonder[2] = akimDegeri8bit;

    uint8_t sicaklikDegeri8bit = (uint8_t)sicaklikDegeri;
    canVeriGonder[3] = sicaklikDegeri8bit;

    HAL_CAN_AddTxMessage(&canHandle, &canGonderBasligi, canVeriGonder, &canGondermeKutusu);
}

void SistemSaat_Yapilandir(void);    // Sistem saat yapılandırması
static void GPIO_Yapilandir(void);   // GPIO yapılandırması
static void ADC1_Yapilandir(void);   // ADC yapılandırması
static void TIM1_Yapilandir(void);   // PWM (Timer1) yapılandırması
static void TIM4_Yapilandir(void);   // Zamanlayıcı (Timer4) yapılandırması
static void CAN_Yapilandir(void);    // CAN yapılandırması

/**
  * @brief  Uygulamanın başlangıç noktası.
  * @retval
  */
int main(void)
{
  
  HAL_Init(); // HAL kütüphanesini başlat

  SistemSaat_Yapilandir();   // sistem saat yapılandırması

  GPIO_Yapilandir();   
  ADC1_Yapilandir();
  TIM1_Yapilandir();
  TIM4_Yapilandir();
  CAN_Yapilandir();

 HAL_TIM_Base_Start_IT(&timBaseHandle4);  // zamanlayıcıyı kesme ile başlat
  
  
  HAL_GPIO_WritePin(RELAY_ON_OFF_GPIO_Port, RELAY_ON_OFF_Pin, 0); // Role kapalı
  HAL_GPIO_WritePin(SD_MSFT_GPIO_Port, SD_MSFT_Pin, 1);          // Mosfet kapalı (SD pin off)
  
  HAL_TIM_PWM_Start(&timPwmHandle1, TIM_CHANNEL_1); // A kanalı PWM başlat
  HAL_TIM_PWM_Start(&timPwmHandle1, TIM_CHANNEL_2); // B kanalı PWM başlat
  HAL_TIM_PWM_Start(&timPwmHandle1, TIM_CHANNEL_3); // C kanalı PWM başlat
  
  canConfigStart(); // CAN haberleşme ayarlarını başlat

  while (1)
  {
   
    ADC_Kanal3_Sec();  // Sıcaklık ADC değerini oku ve hesapla
    ADC_Kanal4_Sec();  // Akım ADC değerini oku ve hesapla
    ADC_Kanal5_Sec();  // Voltaj ADC değerini oku ve hesapla
   ADC_Kanal6_Sec();  // Hız ADC değerini oku
    
    motor_control();   // Motor kontrol fonksiyonu

    if(HAL_GetTick() - onceki_gonderme_zamani >= 1000){ // 1 saniyede bir CAN mesajı gönder
      CanSendMessage(); // CAN mesajı gönder
      onceki_gonderme_zamani = HAL_GetTick(); // Son gönderme zamanını güncelle
    }

   

  }
 
}
/**
  * @brief  Sistem Saat Yapılandırması
  * @retval Yok
  */
void SistemSaatYapilandir(void) // STM32 sistem saat ayarları
{
  RCC_OscInitTypeDef OsilatorAyarlari = {0};      // Osilatör ayarları
  RCC_ClkInitTypeDef SaatAyarlari = {0};          // Saat ayarları
  RCC_PeriphCLKInitTypeDef CevreBirimiSaatAyari = {0}; // Çevre birimi saat ayarları

  /** RCC osilatörlerini belirtilen parametrelere göre başlat */
  OsilatorAyarlari.OscillatorType = RCC_OSCILLATORTYPE_HSE;    // Harici osilatör tipi
  OsilatorAyarlari.HSEState = RCC_HSE_ON;                      // HSE açıldı
  OsilatorAyarlari.HSEPredivValue = RCC_HSE_PREDIV_DIV1;       // HSE bölme faktörü 1
  OsilatorAyarlari.HSIState = RCC_HSI_ON;                      // Dahili osilatör açıldı
  OsilatorAyarlari.PLL.PLLState = RCC_PLL_ON;                  // PLL açıldı
  OsilatorAyarlari.PLL.PLLSource = RCC_PLLSOURCE_HSE;          // PLL kaynağı HSE
  OsilatorAyarlari.PLL.PLLMUL = RCC_PLL_MUL9;                  // PLL çarpanı 9

  if (HAL_RCC_OscConfig(&OsilatorAyarlari) != HAL_OK)
  {
    HataYoneticisi(); // Hata varsa çalışır
  }

  /** CPU, AHB ve APB saatlerini ayarla */
  SaatAyarlari.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                          | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  SaatAyarlari.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; // Sistem saati PLL çıkışı
  SaatAyarlari.AHBCLKDivider = RCC_SYSCLK_DIV1;        // AHB bölücü 1 (bölme yok)
  SaatAyarlari.APB1CLKDivider = RCC_HCLK_DIV2;         // APB1 bölücü 2
  SaatAyarlari.APB2CLKDivider = RCC_HCLK_DIV1;         // APB2 bölücü 1

  if (HAL_RCC_ClockConfig(&SaatAyarlari, FLASH_LATENCY_2) != HAL_OK)
  {
    HataYoneticisi();
  }

  // Çevre birimi saat ayarları (ADC için)
  CevreBirimiSaatAyari.PeriphClockSelection = RCC_PERIPHCLK_ADC;  // ADC saat seçimi
  CevreBirimiSaatAyari.AdcClockSelection = RCC_ADCPCLK2_DIV8;     // ADC saati PCLK2'nin 8’de biri

  if (HAL_RCCEx_PeriphCLKConfig(&CevreBirimiSaatAyari) != HAL_OK)
  {
    HataYoneticisi();
  }
}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
 static void CAN_Yapilandir(void)
{
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 9;                    // Saat bölme oranı 9
  hcan.Init.Mode = CAN_MODE_NORMAL;           // Normal çalışma modu
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;     // Senkronizasyon sıçrama genişliği 1 TQ
  hcan.Init.TimeSeg1 = CAN_BS1_10TQ;          // Time segment 1 = 10 TQ
  hcan.Init.TimeSeg2 = CAN_BS2_5TQ;           // Time segment 2 = 5 TQ
  hcan.Init.TimeTriggeredMode = DISABLE;      // Zaman tetiklemeli mod kapalı
  hcan.Init.AutoBusOff = DISABLE;              // Otomatik bus-off kapalı
  hcan.Init.AutoWakeUp = DISABLE;              // Otomatik uyanma kapalı
  hcan.Init.AutoRetransmission = DISABLE;      // Otomatik yeniden gönderim kapalı
  hcan.Init.ReceiveFifoLocked = DISABLE;       // Receive FIFO kilidi kapalı
  hcan.Init.TransmitFifoPriority = DISABLE;    // Gönderim FIFO önceliği kapalı

  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    HataYoneticisi();   // Başarısız olursa hata işleyicisini çağır
  }
}
/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
 
static void Zamanlayici1_Baslat(void) // TIM1 yapılandırması (PWM modu)
{
  TIM_MasterConfigTypeDef AnaYapilandirma = {0};
  TIM_OC_InitTypeDef PWM_KanalAyar = {0};
  TIM_BreakDeadTimeConfigTypeDef KesmeZamanAyar = {0};

  zamanlayici1.Instance = TIM1;
  zamanlayici1.Init.Prescaler = 2;                           // Zamanlayıcı saat bölme oranı: 2
  zamanlayici1.Init.CounterMode = TIM_COUNTERMODE_UP;        // Sayma yönü: yukarı
  zamanlayici1.Init.Period = 999;                            // Zamanlayıcı periyodu: 999
  zamanlayici1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;  // Saat bölme oranı: 1
  zamanlayici1.Init.RepetitionCounter = 0;                   // Tekrar sayacı: 0
  zamanlayici1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE; // Otomatik yenileme açık

  if (HAL_TIM_PWM_Init(&zamanlayici1) != HAL_OK)
  {
    HataYoneticisi();
  }

  AnaYapilandirma.MasterOutputTrigger = TIM_TRGO_RESET;         // Ana tetikleyici çıkışı sıfırla
  AnaYapilandirma.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; // Ana-köle modu devre dışı

  if (HAL_TIMEx_MasterConfigSynchronization(&zamanlayici1, &AnaYapilandirma) != HAL_OK)
  {
    HataYoneticisi();
  }

  PWM_KanalAyar.OCMode = TIM_OCMODE_PWM1;                   // PWM modu 1
  PWM_KanalAyar.Pulse = 0;                                  // Başlangıç darbe genişliği: 0
  PWM_KanalAyar.OCPolarity = TIM_OCPOLARITY_HIGH;           // Çıkış polaritesi: yüksek
  PWM_KanalAyar.OCNPolarity = TIM_OCNPOLARITY_HIGH;         // Ters çıkış polaritesi: yüksek
  PWM_KanalAyar.OCFastMode = TIM_OCFAST_DISABLE;            // Hızlı mod: devre dışı
  PWM_KanalAyar.OCIdleState = TIM_OCIDLESTATE_RESET;        // Boşta çıkış durumu: sıfırla
  PWM_KanalAyar.OCNIdleState = TIM_OCNIDLESTATE_RESET;      // Boşta ters çıkış durumu: sıfırla

  if (HAL_TIM_PWM_ConfigChannel(&zamanlayici1, &PWM_KanalAyar, TIM_CHANNEL_1) != HAL_OK)
  {
    HataYoneticisi();
  }

  if (HAL_TIM_PWM_ConfigChannel(&zamanlayici1, &PWM_KanalAyar, TIM_CHANNEL_2) != HAL_OK)
  {
    HataYoneticisi();
  }

  if (HAL_TIM_PWM_ConfigChannel(&zamanlayici1, &PWM_KanalAyar, TIM_CHANNEL_3) != HAL_OK)
  {
    HataYoneticisi();
  }

  KesmeZamanAyar.OffStateRunMode = TIM_OSSR_DISABLE;         // "Çalışırken kapalı" modu: devre dışı
  KesmeZamanAyar.OffStateIDLEMode = TIM_OSSI_DISABLE;        // "Boşta kapalı" modu: devre dışı
  KesmeZamanAyar.LockLevel = TIM_LOCKLEVEL_OFF;              // Kilitleme seviyesi: kapalı
  KesmeZamanAyar.DeadTime = 0;                               // Ölü zaman süresi: 0
  KesmeZamanAyar.BreakState = TIM_BREAK_DISABLE;             // Break (kesme) modu: devre dışı
  KesmeZamanAyar.BreakPolarity = TIM_BREAKPOLARITY_HIGH;     // Break polaritesi: yüksek
  KesmeZamanAyar.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE; // Otomatik çıkış: devre dışı

  if (HAL_TIMEx_ConfigBreakDeadTime(&zamanlayici1, &KesmeZamanAyar) != HAL_OK)
  {
    HataYoneticisi();
  }

  /* PWM çıkış pinlerini başlat (GPIO ayarları vs.) */
  HAL_TIM_MspPostInit(&zamanlayici1);
}
/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
 static void Zamanlayici4_Baslat(void)
{
  TIM_ClockConfigTypeDef Saat_Kaynak_Ayari = {0};
  TIM_MasterConfigTypeDef Ana_Senkronizasyon_Ayari = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 35;                      // Önekleyici
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;   // Sayaç Modu: Yukarı sayma
  htim4.Init.Period = 199;                        // Periyot (Sayaç son değeri)
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; // Saat bölme
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE; // Otomatik yenileme ön yükleme kapalı

  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Hata_Yakala();
  }

  Saat_Kaynak_Ayari.ClockSource = TIM_CLOCKSOURCE_INTERNAL; // Dahili saat kaynağı
  if (HAL_TIM_ConfigClockSource(&htim4, &Saat_Kaynak_Ayari) != HAL_OK)
  {
    Hata_Yakala();
  }

  Ana_Senkronizasyon_Ayari.MasterOutputTrigger = TIM_TRGO_RESET; // Ana çıkış tetikleyici sıfırla
  Ana_Senkronizasyon_Ayari.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; // Ana/Çırak modu kapalı

  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &Ana_Senkronizasyon_Ayari) != HAL_OK)
  {
    Hata_Yakala();
  }



}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
 static void GPIO_Baslat(void)
{
  GPIO_InitTypeDef GPIO_Ayarlar = {0};

  /* GPIO Portlarının Saatlerini Aç */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* GPIO çıkış pinlerinin başlangıç durumunu sıfırla (LOW) */
  HAL_GPIO_WritePin(TEST_LED_GPIO_Port, TEST_LED_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, B_L_IN_Pin | C_L_IN_Pin | ROLAY_AÇ_KAPA_Pin | SD_MSFT_Pin, GPIO_PIN_RESET);

  /* TEST_LED_Pin çıkış pini ayarla */
  GPIO_Ayarlar.Pin = TEST_LED_Pin;
  GPIO_Ayarlar.Mode = GPIO_MODE_OUTPUT_PP;       // Push-Pull çıkış modu
  GPIO_Ayarlar.Pull = GPIO_NOPULL;                // Pull-up veya pull-down yok
  GPIO_Ayarlar.Speed = GPIO_SPEED_FREQ_LOW;       // Düşük hız
  HAL_GPIO_Init(TEST_LED_GPIO_Port, &GPIO_Ayarlar);

  /* BREAK_L_Pin ve FRW_RW_L_Pin giriş pinlerini ayarla */
  GPIO_Ayarlar.Pin = BREAK_L_Pin | FRW_RW_L_Pin;
  GPIO_Ayarlar.Mode = GPIO_MODE_INPUT;            // Giriş modu
  GPIO_Ayarlar.Pull = GPIO_NOPULL;                 // Pull-up/pull-down yok
  HAL_GPIO_Init(GPIOA, &GPIO_Ayarlar);

  /* A_L_IN_Pin çıkış pini ayarla */
  GPIO_Ayarlar.Pin = A_L_IN_Pin;
  GPIO_Ayarlar.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_Ayarlar.Pull = GPIO_NOPULL;
  GPIO_Ayarlar.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(A_L_IN_GPIO_Port, &GPIO_Ayarlar);

  /* B_L_IN_Pin, C_L_IN_Pin, ROLAY_AÇ_KAPA_Pin ve SD_MSFT_Pin çıkış pinlerini ayarla */
  GPIO_Ayarlar.Pin = B_L_IN_Pin | C_L_IN_Pin | ROLAY_AÇ_KAPA_Pin | SD_MSFT_Pin;
  GPIO_Ayarlar.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_Ayarlar.Pull = GPIO_NOPULL;
  GPIO_Ayarlar.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_Ayarlar);

  /* HAL_C_L_Pin, HAL_B_L_Pin ve HAL_A_L_Pin pinlerini hem yükselen hem düşen kenar kesmesine ayarla */
  GPIO_Ayarlar.Pin = HAL_C_L_Pin | HAL_B_L_Pin | HAL_A_L_Pin;
  GPIO_Ayarlar.Mode = GPIO_MODE_IT_RISING_FALLING; // Kenar kesme modu (yükselen ve düşen)
  GPIO_Ayarlar.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_Ayarlar);
0
  /* OV_C_DETECT_Pin pinini sadece yükselen kenar kesmesine ayarla */
  GPIO_Ayarlar.Pin = OV_C_DETECT_Pin;
  GPIO_Ayarlar.Mode = GPIO_MODE_IT_RISING;        // Yükselen kenar kesme modu
  GPIO_Ayarlar.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OV_C_DETECT_GPIO_Port, &GPIO_Ayarlar);

  /* EXTI (Dış Kesme) önceliklerini ayarla ve etkinleştir */
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}
/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */void Error_Handler(void)
{
  __disable_irq(); // kesmeleri devre dışı bırak
  while (1) 
  {
  }
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line) //stm ayarı
{

}
#endif /* USE_FULL_ASSERT */  
