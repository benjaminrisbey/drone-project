#include "DroneSimSettings.h"

#include "Misc/Parse.h"

bool FRadioAxisLayout::Matches(uint16 Vendor, uint16 Product) const {
    return !VendorId.IsEmpty() && !ProductId.IsEmpty() &&
           FParse::HexNumber(*VendorId) == static_cast<uint32>(Vendor) &&
           FParse::HexNumber(*ProductId) == static_cast<uint32>(Product);
}

const FRadioAxisLayout* URadioSettings::Find(uint16 Vendor, uint16 Product) const {
    return Radios.FindByPredicate([Vendor, Product](const FRadioAxisLayout& Layout) {
        return Layout.Matches(Vendor, Product);
    });
}
