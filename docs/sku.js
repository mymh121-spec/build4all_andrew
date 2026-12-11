function validateBoxSku(spec) {
  if (!spec || !/^[A-Z][A-Z0-9_]{0,15}$/.test(spec.sku) || typeof spec.sku !== "string")
    throw Error("SKU는 영문 대문자로 시작하는 대문자·숫자·밑줄 1~16자입니다.");
  if (["PARTS","SUPPLIES","LONG_BOX","ROLL_TRAY","BARE_ROLL"].includes(spec.sku))
    throw Error("기존 품목의 코드는 재사용할 수 없습니다.");
  if (!Number.isInteger(spec.marker) || spec.marker<5 || spec.marker>49 || spec.handling!=="box")
    throw Error("사용자 품목은 흡착 상자와 5~49번 마커를 지원합니다.");
  for (const [field,low,high] of [["length_m",.08,.22],["width_m",.08,.16],["height_m",.035,.09],
                                 ["mass_kg",.08,.30],["top_load_kg",0,.30]]) {
    if (!Number.isFinite(spec[field]) || spec[field]<low || spec[field]>high)
      throw Error(field+" 값은 "+low+"~"+high+" 범위여야 합니다.");
  }
  return spec;
}
